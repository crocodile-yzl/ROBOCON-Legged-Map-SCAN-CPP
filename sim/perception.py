"""Real YOLO OBB recognition over rendered, aligned RGB-D camera frames.

Category/OBB come only from pixels and the supplied trained model. Metric
positions use connected physical face planes and supported cube edges,
entirely in the optical frame. A label ROI only seeds face reconstruction.
World conversion
uses the independent pose estimator and a declared nominal base height; the
renderer alone sees the actual base pose to generate images.
"""
from __future__ import annotations

import math
import threading
from dataclasses import dataclass, replace,field

import numpy as np

from .config import (CATEGORY_RGBA, CATEGORY_ZH, HOME, VISION_NOMINAL_BASE_HEIGHT,
                     VISION_MAX_AGE, VISION_ZONE_MIN_COVERAGE,
                     CAMERA_OFFSET, CAMERA_PITCH, CAMERA_FOV_Y, CAMERA_WIDTH,
                     CAMERA_HEIGHT, CAMERA_FOV_X, CAMERA_RANGE, PERCEPTION_HZ)
from .yolo_detector import DEFAULT_MODEL, YoloOBBDetector
from .landmark_localization import LandmarkAlignment,LandmarkMeasurement,map_to_body,qualified_measurement_source

BOX_SIZE = 0.20
BOX_HALF = BOX_SIZE * 0.5


def _quat_rotate(q, v):
    qw, qx, qy, qz = q
    xyz = np.array([qx, qy, qz], dtype=np.float64)
    v = np.asarray(v, dtype=np.float64)
    return v + 2.0 * qw * np.cross(xyz, v) + 2.0 * np.cross(xyz, np.cross(xyz, v))


def _camera_basis(base_quat):
    fwd_local = np.array([math.cos(CAMERA_PITCH), 0., -math.sin(CAMERA_PITCH)])
    right_local = np.array([0., -1., 0.])
    up_local = np.cross(right_local, fwd_local)
    return tuple(_quat_rotate(base_quat, v) for v in (fwd_local, right_local, up_local))


def camera_intrinsics(width=CAMERA_WIDTH, height=CAMERA_HEIGHT):
    focal = height / (2 * math.tan(CAMERA_FOV_Y / 2))
    return focal, focal, (width - 1) / 2, (height - 1) / 2


@dataclass
class CameraDetection:
    """Sensor output: optical x right, y down, z forward, in metres."""
    category: str
    position: np.ndarray
    confidence: float
    points: int
    pixel: tuple[int, int] = (0, 0)
    obb: object | None = None
    stamp: float = -1.
    frame_id: int = 0
    label_offset: np.ndarray | None = None
    source: str=field(default='yolo_obb',kw_only=True)
    category_source: str=field(default='model',kw_only=True)
    geometry_supported: bool=field(default=False,kw_only=True)
    support_pixels: np.ndarray | None=field(default=None,kw_only=True)
    debug_known_index: int | None=field(default=None,kw_only=True)

    def __post_init__(self):
        self.category_zh = CATEGORY_ZH.get(self.category, self.category)


@dataclass
class BoxDetection(CameraDetection):
    """Estimated world observation, with the original optical data retained."""
    camera_position: np.ndarray | None = None


@dataclass
class ZoneObservation:
    level: int | None
    coverage: float
    stamp: float
    quality: float
    support_center: np.ndarray | None = None
    reason: str = "measured"
    source: str = "estimated"
    epoch: int = 0

    def fresh(self, now, max_age=VISION_MAX_AGE):
        return self.level is not None and 0 <= now - self.stamp <= max_age


def valid_estimate(pose):
    return pose is not None and np.asarray(pose).shape == (3,) and np.isfinite(pose).all()


def select_vision_estimate(glim_pose,glim_valid,localizer_pose,localizer_valid):
    """Return validated pose and its provenance atomically; never infer twice."""
    if glim_valid and valid_estimate(glim_pose):
        return np.asarray(glim_pose,dtype=np.float64).copy(),'glim'
    if localizer_valid and valid_estimate(localizer_pose):
        return np.asarray(localizer_pose,dtype=np.float64).copy(),'localizer'
    return None,'invalid'


def select_vision_pose(glim_pose,glim_valid,localizer_pose,localizer_valid):
    """Compatibility wrapper for callers that only need the selected pose."""
    return select_vision_estimate(glim_pose,glim_valid,localizer_pose,localizer_valid)[0]


def camera_extrinsics(estimated_pose,base_height=VISION_NOMINAL_BASE_HEIGHT):
    if not valid_estimate(estimated_pose):
        raise ValueError('World vision requires a finite estimated [x,y,yaw]')
    x, y, yaw = np.asarray(estimated_pose, dtype=np.float64)
    quat = np.array([math.cos(yaw/2), 0., 0., math.sin(yaw/2)])
    fwd, right, up = _camera_basis(quat)
    origin = np.array([x, y, base_height]) + _quat_rotate(quat, CAMERA_OFFSET)
    # Columns map optical xright, ydown, zforward into estimated world.
    return origin, np.column_stack((right, -up, fwd))


def camera_to_world(optical, estimated_pose,base_height=VISION_NOMINAL_BASE_HEIGHT):
    origin, rotation = camera_extrinsics(estimated_pose,base_height)
    return np.asarray(optical) @ rotation.T + origin


def body_to_camera(point):
    fwd, right, up = _camera_basis(np.array([1., 0., 0., 0.]))
    return np.column_stack((right, -up, fwd)).T @ (np.asarray(point) - CAMERA_OFFSET)


def camera_to_body(point):
    """Fixed optical-to-base calibration; independent of any world pose."""
    fwd, right, up = _camera_basis(np.array([1., 0., 0., 0.]))
    return np.asarray(point) @ np.column_stack((right, -up, fwd)).T + CAMERA_OFFSET


def project_optical(point, width=CAMERA_WIDTH, height=CAMERA_HEIGHT):
    fx, fy, cx, cy = camera_intrinsics(width, height)
    point = np.asarray(point)
    if point[-1] <= .01:
        return None
    return np.array([cx + fx * point[0] / point[2], cy + fy * point[1] / point[2]])


def optical_cloud(depth):
    height, width = depth.shape
    v, u = np.mgrid[:height, :width]
    fx, fy, cx, cy = camera_intrinsics(width, height)
    return np.stack(((u-cx) / fx * depth, (v-cy) / fy * depth, depth), axis=-1)


def observe_zone(depth, estimated_pose, category, stamp,base_height=VISION_NOMINAL_BASE_HEIGHT):
    """Measure home support/occupancy from current depth alone.

    A projected floor-grid tests ROI visibility, including blockers outside
    the zone. Empty needs observed ground; one/two boxes require a sufficiently
    wide, horizontal top plane at 0.2/0.4m. Missing, partial or occluded views
    return unknown, never an invented zero. No cargo identities/classes enter.
    """
    unknown = lambda coverage=0.,reason="insufficient_depth": ZoneObservation(None,float(coverage),stamp,0.,reason=reason)
    if not valid_estimate(estimated_pose):
        return unknown()
    origin, rotation = camera_extrinsics(estimated_pose,base_height)
    height, width = depth.shape
    cloud = optical_cloud(depth)
    world = cloud @ rotation.T + origin
    zx, zy = HOME[category]
    gx, gy = np.meshgrid(np.linspace(zx-.15,zx+.15,9), np.linspace(zy-.15,zy+.15,9))
    ground = np.column_stack((gx.ravel(), gy.ravel(), np.zeros(gx.size)))
    optical = (ground-origin) @ rotation
    fx, fy, cx, cy = camera_intrinsics(width,height)
    with np.errstate(divide='ignore', invalid='ignore'):
        u = np.rint(cx + fx*optical[:,0]/optical[:,2]).astype(int)
        v = np.rint(cy + fy*optical[:,1]/optical[:,2]).astype(int)
    visible = (optical[:,2]>.08)&(optical[:,2]<CAMERA_RANGE)&(u>=0)&(u<width)&(v>=0)&(v<height)
    sample = np.full((len(u),3),np.nan)
    sample[visible] = world[v[visible],u[visible]]
    # Foreground hits outside the zone mean another object hides this ROI.
    owned = np.isfinite(sample).all(axis=1)&(abs(sample[:,0]-zx)<.19)&(abs(sample[:,1]-zy)<.19)
    coverage = float(owned.mean())
    # Inspect the visible subset before accepting FOV clipping as the sole
    # missing-coverage reason (the support memory policy depends on this).
    nvisible=int(visible.sum())
    if nvisible==0:
        return unknown(0.,'out_of_view')
    finite=np.isfinite(sample).all(axis=1)
    if finite[visible].mean()<.90:
        return unknown(coverage,'missing_depth')
    if owned[visible].mean()<.90:
        return unknown(coverage,'foreground_occlusion')
    if visible.mean()<VISION_ZONE_MIN_COVERAGE:
        return unknown(visible.mean(),'fov_clipped')
    if coverage < VISION_ZONE_MIN_COVERAGE:
        return unknown(coverage,'foreground_occlusion')
    ground_seen = owned & (abs(sample[:,2]) < .025)
    roi = np.isfinite(world).all(axis=2)&(abs(world[:,:,0]-zx)<.19)&(abs(world[:,:,1]-zy)<.19)
    elevated=world[roi & (world[:,:,2]>.04)]
    # A suspended object can sit outside rays aimed at the floor grid. Never
    # call that empty just because we can see ground underneath it.
    if ground_seen.mean() >= .90 and len(elevated)<12:
        return ZoneObservation(0, coverage, stamp, float(ground_seen.mean()))
    for level in (2,1):
        top = BOX_SIZE * level
        candidate = world[roi & (abs(world[:,:,2]-top)<.015)]
        if len(candidate)<40:
            continue
        lo, hi = np.percentile(candidate,[5,95],axis=0)
        if min((hi-lo)[:2])<.11:
            continue
        center = np.median(candidate,axis=0)
        _, singular, vh = np.linalg.svd(candidate[::max(1,len(candidate)//1200)]-center,full_matrices=False)
        if abs(vh[-1,2])<.95 or singular[-1]/max(singular[1],1e-8)>.15:
            continue
        # Require visible vertical support down toward ground, not just a
        # horizontal top slab (an arm/carried object may occlude this zone).
        # Side observations must stay near the observed footprint and span
        # every height band. Missing support is unknown, not nominal support.
        side=world[roi & (world[:,:,2]>.015) & (world[:,:,2]<top-.015)]
        if not len(side):
            continue
        within=(side[:,0]>=lo[0]-.03)&(side[:,0]<=hi[0]+.03)&(side[:,1]>=lo[1]-.03)&(side[:,1]<=hi[1]+.03)
        histogram,_=np.histogram(side[within,2],bins=np.linspace(.02,top-.02,7))
        if np.any(histogram<8):
            continue
        support = np.array([(lo[0]+hi[0])/2,(lo[1]+hi[1])/2,float(np.median(candidate[:,2]))])
        return ZoneObservation(level, coverage, stamp, min(1.,len(candidate)/200), support)
    return unknown(coverage)



@dataclass
class ZoneSupportMemory:
    observation: ZoneObservation
    estimated_pose: np.ndarray
    category: str
    source: str
    epoch: int
    frame_identity: object = None

    def usable(self,depth,estimated_pose,category,source,epoch,now,current,base_height=VISION_NOMINAL_BASE_HEIGHT):
        obs=self.observation
        if (not valid_estimate(estimated_pose) or category!=self.category or source!=self.source
                or epoch!=self.epoch or not obs.fresh(now,3.)):
            return False
        delta=np.asarray(estimated_pose)-self.estimated_pose
        angle=(delta[2]+math.pi)%(2*math.pi)-math.pi
        if np.linalg.norm(delta[:2])>.25 or abs(angle)>.15:
            return False
        if current.level is None and current.reason!='fov_clipped':
            return False
        if current.level is not None and current.level!=obs.level:
            return False
        origin,rotation=camera_extrinsics(estimated_pose,base_height)
        world=optical_cloud(depth)@rotation.T+origin
        zx,zy=HOME[category]
        roi=np.isfinite(world).all(axis=2)&(abs(world[:,:,0]-zx)<.19)&(abs(world[:,:,1]-zy)<.19)
        # Any newly higher surface contradicts the measured empty/support level.
        if np.count_nonzero(roi&(world[:,:,2]>obs.level*BOX_SIZE+.035))>=12:
            return False
        support=np.array([zx,zy,0.]) if obs.level==0 else obs.support_center
        if support is None:
            return False
        half=.14 if obs.level==0 else .065
        xx,yy=np.meshgrid(np.linspace(support[0]-half,support[0]+half,7),
                          np.linspace(support[1]-half,support[1]+half,7))
        points=np.column_stack((xx.ravel(),yy.ravel(),np.full(xx.size,support[2])))
        optical=(points-origin)@rotation
        fx,fy,cx,cy=camera_intrinsics(depth.shape[1],depth.shape[0])
        u=np.rint(cx+fx*optical[:,0]/optical[:,2]).astype(int)
        v=np.rint(cy+fy*optical[:,1]/optical[:,2]).astype(int)
        visible=(optical[:,2]>.08)&(u>=0)&(u<depth.shape[1])&(v>=0)&(v<depth.shape[0])
        if visible.sum()<4:
            return False
        observed=depth[v[visible],u[visible]]
        if np.isfinite(observed).mean()<.9:
            return False
        residual=observed-optical[visible,2]
        return bool(np.all(np.isfinite(residual)) and np.max(abs(residual))<.035)


@dataclass
class _FaceGeometry:
    box: object
    seed: np.ndarray
    normal: np.ndarray
    cloud: np.ndarray
    pixels: np.ndarray
    seed_count: int
    observed_boundary: np.ndarray


def _surface_normals(cloud):
    """Unnormalized local depth normals; invalid borders carry no support."""
    normals=np.zeros_like(cloud)
    normals[1:-1,1:-1]=np.cross(cloud[1:-1,2:]-cloud[1:-1,:-2],
                              cloud[2:,1:-1]-cloud[:-2,1:-1])
    return normals


def _depth_face(box, depth, cloud, local_normals=None):
    """A label seeds a physical face; its printed ROI is not the face center."""
    from scipy.ndimage import label, binary_erosion, maximum_filter
    height, width = depth.shape
    corners = box.corners()
    x0, x1 = max(0,int(np.floor(corners[:,0].min()))), min(width,int(np.ceil(corners[:,0].max()))+1)
    y0, y1 = max(0,int(np.floor(corners[:,1].min()))), min(height,int(np.ceil(corners[:,1].max()))+1)
    if x1<=x0 or y1<=y0:
        return None
    yy,xx=np.mgrid[y0:y1,x0:x1];dx,dy=xx-box.cx,yy-box.cy
    c,s=math.cos(box.angle),math.sin(box.angle)
    mask=((abs(dx*c+dy*s)<box.w*.36)&(abs(-dx*s+dy*c)<box.h*.36)
          &np.isfinite(depth[y0:y1,x0:x1])&(depth[y0:y1,x0:x1]>.08))
    points=cloud[y0:y1,x0:x1][mask]
    if len(points)<20:
        return None
    if len(points)>1600:
        points=points[::int(math.ceil(len(points)/1600))]
    for _ in range(3):
        seed=np.median(points,axis=0)
        _,singular,vh=np.linalg.svd(points-seed,full_matrices=False)
        if singular[1]<.005:
            return None
        normal=vh[-1];residual=abs((points-seed)@normal)
        keep=residual<max(.0025,float(np.median(residual))*2.5)
        if keep.sum()<20:
            return None
        if keep.all():
            break
        points=points[keep]
    if float(np.sqrt(np.mean(((points-seed)@normal)**2)))>.003:
        return None
    if normal@(-seed)<0:
        normal=-normal
    delta=cloud-seed
    if local_normals is None:
        local_normals=_surface_normals(cloud)
    norm2=np.sum(local_normals*local_normals,axis=2)
    same_surface=(norm2>1e-16)&((local_normals@normal)**2>.95**2*norm2)
    support=(np.isfinite(cloud).all(axis=2)&same_surface
             &(abs(delta@normal)<.002)&(np.sum(delta*delta,axis=2)<.31**2))
    components,_=label(support)
    seeds=components[y0:y1,x0:x1][mask];seeds=seeds[seeds>0]
    if len(seeds)<20:
        return None
    component=components==int(np.bincount(seeds).argmax())
    v,u=np.nonzero(component)
    if len(u)<40:
        return None
    # A missing-depth cut or a foreground occluder is not a physical cube edge.
    # The two-pixel neighborhood includes the edge pixels excluded by local
    # normal estimation, so NaNs cannot manufacture an apparently valid top.
    finite=np.isfinite(depth)&(depth>.08)
    unobscured=binary_erosion(finite,iterations=2)
    foreground=np.where(finite,delta@normal,np.inf)
    unobscured &= maximum_filter(foreground,size=5)<.003
    boundary=component&~binary_erosion(component)
    return _FaceGeometry(box,seed,normal,cloud[component],np.column_stack((u,v)),len(points),
                         (boundary&unobscured)[component])


def _face_rectangle(face,shape):
    """Infer the known square only from observed physical edges, never image cuts.

    A visible horizontal top already constrains contact height. Its two in-plane
    coordinates need measured perpendicular edges; a viewport cut can hide the
    opposite edge. A vertical face additionally needs its actual upper edge.
    """
    from scipy.spatial import ConvexHull,QhullError
    height,width=shape;pixels=face.pixels;n=face.normal
    fwd,right,up=_camera_basis(np.array([1.,0.,0.,0.]))
    body_rotation=np.column_stack((right,-up,fwd))
    normal_body=body_rotation@n
    if normal_body[2]<-.85:
        return None
    helper=np.eye(3)[int(np.argmin(abs(n)))];a=np.cross(n,helper);a/=np.linalg.norm(a);b=np.cross(n,a)
    basis=np.column_stack((a,b));xy=(face.cloud-face.seed)@basis
    try:
        hull=xy[ConvexHull(xy).vertices]
    except QhullError:
        return None
    boundary=face.observed_boundary
    interior=(pixels[:,0]>1)&(pixels[:,0]<width-2)&(pixels[:,1]>1)&(pixels[:,1]<height-2)
    edges=np.roll(hull,-1,axis=0)-hull
    angles=np.unique(np.round(np.arctan2(edges[:,1],edges[:,0])%(math.pi/2),5));best=None
    for angle in angles:
        c,s=math.cos(angle),math.sin(angle);rotation=np.array([[c,-s],[s,c]])
        projected=xy@rotation;lo,hi=np.percentile(projected,[.2,99.8],axis=0)
        supports=[];centers=[];valid=True
        for axis in (0,1):
            supported=[];viewport=[]
            for bound in (lo[axis],hi[axis]):
                band=abs(projected[:,axis]-bound)<.004
                edge=band & boundary & interior
                along=projected[edge,1-axis]
                supported.append(len(along)>=8 and np.ptp(along)>.07)
                viewport.append(bool(band.any() and np.mean(~interior[band])>.15))
            span=hi[axis]-lo[axis]
            if all(supported):
                if not .184<=span<=.214:valid=False;break
                centers.append((lo[axis]+hi[axis])*.5)
            elif supported[0] and viewport[1]:
                centers.append(lo[axis]+BOX_HALF)
            elif supported[1] and viewport[0]:
                centers.append(hi[axis]-BOX_HALF)
            else:
                valid=False;break
            supports.append(supported)
        if not valid:
            continue
        centered=projected-np.asarray(centers)
        if np.any(np.percentile(abs(centered),99.5,axis=0)>.108):
            continue
        histogram,_,_=np.histogram2d(centered[:,0],centered[:,1],bins=5,range=((-BOX_HALF,BOX_HALF),(-BOX_HALF,BOX_HALF)))
        if np.count_nonzero(histogram)<15:
            continue
        if abs(normal_body[2])<.4:
            # Determine which in-plane rectangle axis points body-up, then
            # require that actual top edge rather than extrapolating above it.
            axes=basis@rotation
            up_components=(body_rotation@axes)[2]
            vertical=int(np.argmax(abs(up_components)));upper=1 if up_components[vertical]>0 else 0
            if not supports[vertical][upper]:
                continue
        score=sum(sum(v) for v in supports)
        candidate=face.seed+basis@(rotation@np.asarray(centers))-BOX_HALF*n
        if best is None or score>best[0]:best=(score,candidate)
        if score==4:
            break
    return None if best is None else best[1]

def _paired_center(first,second,shape):
    """Adjacent side planes constrain XY; supported common top edges constrain Z."""
    if first.box.category!=second.box.category or abs(first.normal@second.normal)>.10:
        return None
    if np.linalg.norm(first.seed-BOX_HALF*first.normal-second.seed+BOX_HALF*second.normal)>.22:
        return None
    up=np.cross(first.normal,second.normal);up/=np.linalg.norm(up)
    body_up=camera_to_body(up)-camera_to_body(np.zeros(3))
    if abs(body_up[2])<.88:
        return None
    if body_up[2]<0:up=-up
    heights=[];spans=[];height,width=shape
    for face in (first,second):
        values=face.cloud@up;low,top=np.percentile(values,[.5,99.5]);spans.append(top-low)
        top_band=values>=top-.004
        observed=top_band&face.observed_boundary
        if np.count_nonzero(observed)<8:
            return None
        band=face.pixels[observed]
        interior=(band[:,0]>1)&(band[:,0]<width-2)&(band[:,1]>1)&(band[:,1]<height-2)
        if len(band)<12 or interior.mean()<.80:
            return None
        heights.append(top)
    if abs(heights[0]-heights[1])>.006 or not any(.184<=s<=.214 for s in spans):
        return None
    matrix=np.array([first.normal,second.normal,up])
    if np.linalg.cond(matrix)>1.25:
        return None
    center=np.linalg.solve(matrix,[first.normal@first.seed-BOX_HALF,second.normal@second.seed-BOX_HALF,np.mean(heights)-BOX_HALF])
    for face,other in ((first,second.normal),(second,first.normal)):
        relative=face.cloud-center;horizontal=relative@other;vertical=relative@up
        if (np.percentile(abs(horizontal),99.5)>.111 or np.percentile(abs(vertical),99.5)>.111
                or np.ptp(np.percentile(horizontal,[.5,99.5]))<.07):
            return None
    return center


def _invalid_primary_over_cube(boxes,center,support,shape,cloud=None):
    """Reject unresolved higher raw faces locally; never promote a weaker face.

    Reflection bounds complete support. Partial support can underbound the cube,
    so an intersecting known-cube circumsphere ray remains conservatively unknown.
    Finite depth clearly at another cube excludes that unrelated raw label.
    """
    from scipy.spatial import ConvexHull,QhullError
    if not boxes:return False
    fx,fy,cx,cy=camera_intrinsics(shape[1],shape[0])
    points=np.concatenate([f.cloud for f in support])
    points=np.concatenate((points,2*center-points))
    hull=None
    if len(points)>=4 and np.all(points[:,2]>.01):
        projected=points[:,:2]/points[:,2,None]*[fx,fy]+[cx,cy]
        try:hull=ConvexHull(projected)
        except QhullError:pass
    for box in boxes:
        if cloud is not None:
            bx,by=int(np.floor(box.cx+.5)),int(np.floor(box.cy+.5))
            center_far=(0<=bx<shape[1] and 0<=by<shape[0]
                        and np.isfinite(cloud[by,bx]).all()
                        and cloud[by,bx,2]>.08
                        and np.linalg.norm(cloud[by,bx]-center)>.185)
            corners=box.corners()
            x0,x1=max(0,int(np.floor(corners[:,0].min()))),min(shape[1],int(np.ceil(corners[:,0].max()))+1)
            y0,y1=max(0,int(np.floor(corners[:,1].min()))),min(shape[0],int(np.ceil(corners[:,1].max()))+1)
            yy,xx=np.mgrid[y0:y1,x0:x1];dx,dy=xx-box.cx,yy-box.cy
            c,s=math.cos(box.angle),math.sin(box.angle)
            u,v=dx*c+dy*s,-dx*s+dy*c
            roi=(abs(u)<box.w*.36)&(abs(v)<box.h*.36)
            samples=cloud[y0:y1,x0:x1][roi]
            finite=np.isfinite(samples).all(axis=1)&(samples[:,2]>.08)
            # Missing own-cube depth plus a few distant background pixels is
            # unknown. Independence needs dense, distributed outside support;
            # any near-cube sample prevents this exclusion.
            if center_far and np.count_nonzero(finite)>=12 and finite.mean()>=.80:
                spans=np.ptp(np.column_stack((u[roi][finite],v[roi][finite])),axis=0)
                if (np.all(spans>=np.array([box.w,box.h])*.36)
                        and np.all(np.linalg.norm(samples[finite]-center,axis=1)>.185)):
                    continue
        inside=hull is not None and np.all(hull.equations[:,:2]@[box.cx,box.cy]+hull.equations[:,2]<=1e-8)
        ray=np.array([(box.cx-cx)/fx,(box.cy-cy)/fy,1.]);ray/=np.linalg.norm(ray)
        distance=np.linalg.norm(center-ray*float(center@ray))
        if inside or (center@ray>0 and distance<=math.sqrt(3)*BOX_HALF+.006):
            return True
    return False


def reconstruct_cube_detections(boxes,depth,stamp=-1.,frame_id=0):
    """Supported 200mm cubes in the optical frame, independent of simulator state.

    Per-face planes survive until compatible geometry has been reconstructed.
    Neither a printed ROI centroid nor a nominal height is a grasp fallback.
    """
    depth=np.asarray(depth);cloud=optical_cloud(depth);local_normals=_surface_normals(cloud)
    faces=[];invalid_faces=[];candidates=[]
    for box in boxes:
        face=_depth_face(box,depth,cloud,local_normals)
        if face is None:invalid_faces.append(box)
        else:faces.append(face)
    for i,first in enumerate(faces):
        for second in faces[i+1:]:
            center=_paired_center(first,second,depth.shape)
            if center is not None:candidates.append((2,center,(first,second)))
        center=_face_rectangle(first,depth.shape)
        if center is not None:candidates.append((1,center,(first,)))
    # The strongest label of this physical cube remains the primary frame.
    # A weaker side may supply edges, but cannot replace the primary category.
    ranked=[]
    for count,center,support in candidates:
        compatible=[f for f in faces
            if abs(float(f.normal@(center-f.seed))+BOX_HALF)<.006
            and np.percentile(np.linalg.norm(f.cloud-center,axis=1),99.5)<.185]
        primary=max(compatible,key=lambda f:f.box.confidence)
        if _invalid_primary_over_cube([b for b in invalid_faces if b.confidence>primary.box.confidence],
                                      center,support,depth.shape,cloud):
            continue
        if primary.box.category!=support[0].box.category:
            continue
        ranked.append((count,center,support,primary))
    ranked.sort(key=lambda x:(-x[3].box.confidence,-x[0]))
    detections=[]
    for _,center,support,best in ranked:
        if not np.isfinite(center).all() or center[2]<=.08:
            continue
        if any(np.linalg.norm(d.position-center)<.14 for d in detections):
            continue
        pixel=project_optical(center,width=depth.shape[1],height=depth.shape[0])
        detections.append(CameraDetection(best.box.category,center,float(best.box.confidence),
            sum(len(f.cloud) for f in support),tuple(pixel),best.box,stamp,frame_id,best.seed-center))
    return detections


def depth_box_position(box,depth,origin,fwd,right,up):
    """Compatibility single-face entry point; unsupported physical edges are unknown."""
    detections=reconstruct_cube_detections([box],depth)
    if not detections:
        return None
    optical=detections[0].position;rotation=np.column_stack((right,-np.asarray(up),fwd))
    return np.asarray(origin)+rotation@optical,detections[0].points


def _depth_geometry_faces(depth):
    from scipy.ndimage import label,binary_erosion,maximum_filter
    cloud=optical_cloud(depth);normals=_surface_normals(cloud);length=np.linalg.norm(normals,axis=2)
    valid=np.isfinite(cloud).all(axis=2)&(depth>.08)&(length>1e-8)
    units=np.zeros_like(normals);units[valid]=normals[valid]/length[valid,None]
    visited=np.zeros(depth.shape,bool);faces=[]
    for y in range(6,depth.shape[0]-6,12):
        for x in range(6,depth.shape[1]-6,12):
            if not valid[y,x] or visited[y,x]:continue
            n=units[y,x].copy();seed=cloud[y,x].copy()
            if n@(-seed)<0:n=-n
            support=valid&(abs(units@n)>.95)&(abs((cloud-seed)@n)<.002)
            labels,_=label(support);part=labels==labels[y,x]
            visited|=part
            if np.count_nonzero(part)<40:continue
            points=cloud[part];sample=points[::max(1,int(np.ceil(len(points)/1600)))];seed=np.median(sample,axis=0)
            _,singular,vh=np.linalg.svd(sample-seed,full_matrices=False)
            if singular[1]<.005:continue
            n=vh[-1]
            if n@(-seed)<0:n=-n
            if np.sqrt(np.mean(((sample-seed)@n)**2))>.003:continue
            delta=cloud-seed
            support=valid&(abs(units@n)>.95)&(abs(delta@n)<.002)
            labels,_=label(support);part=labels==labels[y,x]
            if labels[y,x]==0 or np.count_nonzero(part)<40:continue
            visited|=part
            v,u=np.nonzero(part)
            finite=np.isfinite(depth)&(depth>.08)
            unobscured=binary_erosion(finite,iterations=2)
            unobscured&=maximum_filter(np.where(finite,delta@n,np.inf),size=5)<.003
            boundary=part&~binary_erosion(part)
            # This explicit non-YOLO marker is admitted only in known-box debug.
            box=CameraDetection('debug_depth',seed,0.,len(sample),source='depth_geometry',category_source='bypassed',geometry_supported=True)
            faces.append(_FaceGeometry(box,seed,n,cloud[part],np.column_stack((u,v)),len(sample),(boundary&unobscured)[part]))
    return faces

def deduplicate_depth_candidates(detections):
    groups=[]
    for detection in detections:
        for group in groups:
            if all(np.linalg.norm(detection.position-old.position)<=.020 for old in group):
                group.append(detection);break
        else:groups.append([detection])
    return [group[0] for group in groups]


def depth_geometry_detections(depth,stamp=-1.,frame_id=0):
    """Unclassified supported cubes from optical depth alone, for explicit debug."""
    depth=np.asarray(depth);faces=_depth_geometry_faces(depth);detections=[]
    for i,face in enumerate(faces):
        centers=[]
        center=_face_rectangle(face,depth.shape)
        if center is not None:centers.append((center,len(face.cloud),face.pixels))
        for other in faces[:i]:
            center=_paired_center(other,face,depth.shape)
            if center is not None:centers.append((center,len(face.cloud)+len(other.cloud),
                                                   np.concatenate((face.pixels,other.pixels))))
        for center,points,pixels in centers:
            if np.isfinite(center).all() and center[2]>.08:
                detections.append(CameraDetection('debug_depth',center,0.,points,
                    tuple(project_optical(center,depth.shape[1],depth.shape[0])),stamp=stamp,frame_id=frame_id,
                    source='depth_geometry',category_source='bypassed',geometry_supported=True,
                    support_pixels=pixels.copy()))
    return deduplicate_depth_candidates(detections)


class DepthBoxDetector:
    """Rendered RGB -> trained OBB -> aligned depth -> optical-frame box center.

    The GL context is created lazily by scan(), then freed by close() on that
    same thread. Native viewer uses GLFW for both contexts; headless callers
    may select MUJOCO_GL=egl before importing MuJoCo.
    """

    def __init__(self, model, data, model_path=DEFAULT_MODEL, confidence=.25, iou=.45,debug_known_boxes=False):
        import mujoco
        self.mujoco, self.model, self.data = mujoco, model, data
        self.debug_known_boxes=bool(debug_known_boxes)
        self.yolo = None if self.debug_known_boxes else YoloOBBDetector(model_path, confidence, iou)
        self._renderer = None
        self._owner = None
        self.last_scan_points = 0
        self.last_rgb = np.zeros((CAMERA_HEIGHT, CAMERA_WIDTH, 3), dtype=np.uint8)
        self.last_depth = np.zeros((CAMERA_HEIGHT, CAMERA_WIDTH), dtype=np.float32)
        self.last_obbs = []
        self.frame_id = 0
        self.last_segmentation = None
        self._debug_geom_indices = {}
        if self.debug_known_boxes and model is not None:
            import re
            for geom_id in range(model.ngeom):
                name=mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,geom_id)
                match=re.fullmatch(r'block_(\d+)_geom',name or '')
                if match is not None:
                    index=int(match.group(1))
                    if (name==f'block_{index}_geom'
                            and mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_GEOM,name)==geom_id):
                        self._debug_geom_indices[geom_id]=index

    def _render(self, origin, fwd, up):
        mujoco = self.mujoco
        if self._renderer is None:
            self._owner = threading.get_ident()
            self._renderer = mujoco.Renderer(self.model, height=CAMERA_HEIGHT, width=CAMERA_WIDTH)
        if self._owner != threading.get_ident():
            raise RuntimeError('DepthBoxDetector.scan must run on the rendering owner thread')
        renderer = self._renderer
        renderer.update_scene(self.data)
        renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
        renderer.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
        near = self.model.vis.map.znear * self.model.stat.extent
        far = self.model.vis.map.zfar * self.model.stat.extent
        for camera in renderer.scene.camera:
            camera.pos[:] = origin
            camera.forward[:] = fwd
            camera.up[:] = up
            camera.frustum_near = near
            camera.frustum_far = far
            camera.frustum_top = near * math.tan(CAMERA_FOV_Y / 2)
            camera.frustum_bottom = -camera.frustum_top
            camera.frustum_center = 0
            camera.frustum_width = 0  # renderer derives horizontal FOV from viewport aspect
            camera.orthographic = 0
        renderer.disable_depth_rendering()
        rgb = renderer.render().copy()
        renderer.enable_depth_rendering()
        try:
            depth = renderer.render().copy()
        finally:
            renderer.disable_depth_rendering()
        self.last_segmentation=None
        if self.debug_known_boxes:
            renderer.enable_segmentation_rendering()
            try:
                # No scene/camera update: these labels belong to this RGB-D frame.
                self.last_segmentation=renderer.render().copy()
            finally:
                renderer.disable_segmentation_rendering()
                renderer.disable_depth_rendering()
        depth[~np.isfinite(depth) | (depth > CAMERA_RANGE) | (depth <= 0)] = np.nan
        return rgb, depth

    def scan(self, base_pos, base_quat, now=None):
        fwd, right, up = _camera_basis(base_quat)
        origin = np.asarray(base_pos, dtype=np.float64) + _quat_rotate(base_quat, CAMERA_OFFSET)
        self.last_segmentation=None
        self.last_rgb, self.last_depth = self._render(origin, fwd, up)
        self.last_obbs = [] if self.debug_known_boxes else self.yolo.predict(self.last_rgb)
        self.frame_id += 1
        stamp = float(self.data.time) if now is None else float(now)
        detections = (depth_geometry_detections(self.last_depth,stamp,self.frame_id) if self.debug_known_boxes
                      else reconstruct_cube_detections(self.last_obbs,self.last_depth,stamp,self.frame_id))
        self.last_scan_points = sum(d.points for d in detections)
        if self.debug_known_boxes:
            self._annotate_debug_identities(detections)
        return detections

    def _annotate_debug_identities(self,detections):
        """Debug box ID from the actual face pixels, never from scheduled target."""
        labels=self.last_segmentation
        depth=self.last_depth
        for detection in detections:
            detection.debug_known_index=None
        if labels is None or np.asarray(labels).shape!=(*depth.shape,2):
            return
        cloud=optical_cloud(depth)
        for detection in detections:
            pixels=detection.support_pixels
            if pixels is None:
                continue
            pixels=np.asarray(pixels)
            if (pixels.ndim!=2 or pixels.shape[1]!=2 or not np.isfinite(pixels).all()
                    or np.any(pixels!=np.floor(pixels))):
                continue
            pixels=np.unique(pixels.astype(int),axis=0)
            u,v=pixels.T
            if np.any((u<0)|(v<0)|(u>=depth.shape[1])|(v>=depth.shape[0])):
                continue
            samples=cloud[v,u]
            supported=np.isfinite(samples).all(axis=1)&(np.linalg.norm(samples-detection.position,axis=1)<=.18)
            if np.count_nonzero(supported)<12:
                continue
            selected=labels[v[supported],u[supported]]
            # MuJoCo Renderer returns [object ID, object type], not raw segid.
            geometries=selected[:,1]==int(self.mujoco.mjtObj.mjOBJ_GEOM)
            counts={index:int(np.count_nonzero(geometries&(selected[:,0]==geom)))
                    for geom,index in self._debug_geom_indices.items()}
            agreeing=[index for index,count in counts.items() if count/len(selected)>.90]
            if len(agreeing)==1:
                detection.debug_known_index=agreeing[0]

    def close(self):
        if self._renderer is not None:
            if self._owner != threading.get_ident():
                raise RuntimeError('Close camera renderer on the scan owner thread')
            self._renderer.close()
            self._renderer = None
            self._owner = None


class PerceptionWorld:
    """Associate detections with cargo identities and expose box positions."""

    def __init__(self, model, data, cargo, detector: DepthBoxDetector | None = None):
        self.cargo = cargo
        self.detector = detector or DepthBoxDetector(model, data)
        self.positions: dict[int, np.ndarray] = {}
        self.last_seen: dict[int, float] = {}
        self.last_scan_time = -1.0
        self.detections: list[BoxDetection] = []
        self.reset()

    def reset(self) -> None:
        self.positions = {c.index: np.asarray(c.initial,dtype=np.float64).copy() for c in self.cargo.cargo}
        self.landmarks={index:p.copy() for index,p in self.positions.items()}
        for point in self.landmarks.values():point.flags.writeable=False
        self.alignment=LandmarkAlignment(allow_depth_geometry=getattr(self,'debug_known_boxes',False))
        self.landmark_target=None
        self.alignment_locked=False
        self.alignment_readonly=False
        self.alignment_allow_commit=True
        self.raw_pose=None;self.raw_stamp=-1.;self.raw_generation=0
        self.base_height=VISION_NOMINAL_BASE_HEIGHT
        self.landmark_evidence=None
        self.retired_landmarks=set()
        self.calibration_after_frame=-1;self.calibration_after_stamp=-1.
        self.sources = {c.index:'prior' for c in self.cargo.cargo}
        self.last_seen = {c.index:-1. for c in self.cargo.cargo}
        self.categories = {}
        self.observations = {}
        self.visible_indices = set()
        self.zones = {cat: ZoneObservation(None,0.,-1.,0.) for cat in HOME}
        self.last_scan_time = -1.
        self.detections = []
        self.camera_detections = []
        self.estimated_pose = None
        self.context_pose = None
        self.estimator_valid = False
        self.pose_source = "invalid"
        self.epoch = getattr(self,"epoch",0)+1
        self.zone_memories = {}

    def invalidate_context(self):
        """Invalidate action evidence immediately, preserving only search history."""
        self.epoch+=1
        self.zone_memories.clear()
        self.last_seen={index:-1. for index in self.last_seen}
        self.observations.clear()
        self.visible_indices.clear()
        self.estimator_valid=False
        self.estimated_pose=None
        self.context_pose=None
        self.pose_source='invalid'
        self.detections=[]
        self.alignment.clear()

    def prepare_estimate(self,raw_pose,raw_stamp,now,source,generation=0):
        context=(source,generation,self.epoch)
        if self.alignment.context!=context:
            self.alignment.clear(context)
            self.landmark_evidence=None
        self.raw_pose=np.asarray(raw_pose,dtype=float).copy() if valid_estimate(raw_pose) else None
        self.raw_stamp=float(raw_stamp);self.raw_generation=generation
        corrected,height=self.alignment.corrected(self.raw_pose,self.raw_stamp,now,context)
        self.context_pose=corrected;self.base_height=height
        return corrected,height

    def adopt_place_anchor(self,anchor,current_pose,now):
        """Keep the completed placement's measured XY for the next navigation."""
        context=(self.pose_source,self.raw_generation,self.epoch,self.alignment.revision)
        if (anchor is None or not self.estimator_valid or anchor.context!=context
                or self.alignment.context!=context[:3] or not valid_estimate(current_pose)):
            return None
        current,_=self.alignment.corrected(self.raw_pose,self.raw_stamp,now,context[:3])
        if current is None or not np.allclose(current,current_pose,rtol=0.,atol=1e-6):
            return None
        anchored=anchor.pose(current,context)
        if anchored is None or not self.alignment.adopt_navigation_xy(
                self.raw_pose,self.raw_stamp,now,context[:3],anchored,anchor.identity):
            return None
        self.landmark_target=None;self.landmark_evidence=None
        self.alignment_locked=False;self.alignment_readonly=False;self.alignment_allow_commit=False
        self.zone_memories.clear();self.observations.clear();self.visible_indices.clear()
        self.last_seen={index:-1. for index in self.last_seen}
        self.detections=[];self.camera_detections=[];self.last_scan_time=-1.
        self.zones={cat:ZoneObservation(None,0.,-1.,0.) for cat in HOME}
        self.estimated_pose=anchored.copy();self.context_pose=anchored.copy()
        return anchored.copy()

    def update(self, capture_pos, capture_quat, now, estimated_pose=None, pose_source="estimated",raw_stamp=None,generation=0):
        camera = self.detector.scan(capture_pos,capture_quat,now)
        return self.ingest(camera,estimated_pose,now,pose_source,raw_stamp,generation)

    def ingest(self, camera_detections, estimated_pose, now, pose_source="estimated",raw_stamp=None,generation=0):
        """Convert frozen sensor data using only the independent pose estimate."""
        self.camera_detections = list(camera_detections)
        self.last_scan_time = float(now)
        self.pose_source=pose_source
        corrected,height=self.prepare_estimate(estimated_pose,now if raw_stamp is None else raw_stamp,now,pose_source,generation)
        self.estimator_valid = valid_estimate(corrected)
        self.estimated_pose = corrected
        # Match against the pre-update estimate before solving translation.
        self.retired_landmarks.update(c.index for c in self.cargo.cargo if c.side!=0 or c.deposited_zone)
        eligible=[c for c in self.cargo.cargo if c.index not in self.retired_landmarks]
        matches=[]
        if self.estimator_valid and self.landmark_target is not None:
            for det in camera_detections:
                if (not qualified_measurement_source(det,getattr(self,'debug_known_boxes',False))
                        or det.points<12 or not np.isfinite(det.position).all()):continue
                projected=camera_to_world(det.position,corrected,height)
                if getattr(self,'debug_known_boxes',False):
                    index=det.debug_known_index
                    if index!=self.landmark_target or not any(c.index==index for c in eligible):
                        continue
                    residual=float(np.linalg.norm(projected[:2]-self.landmarks[index][:2]))
                    if residual<=.60:
                        matches.append((det.confidence,det,residual))
                    continue
                distances=sorted((float(np.linalg.norm(projected[:2]-self.landmarks[c.index][:2])),c.index) for c in eligible)
                if not distances or distances[0][0]>.60 or distances[0][1]!=self.landmark_target:continue
                if len(distances)>1 and distances[1][0]-distances[0][0]<.15:continue
                matches.append((det.confidence,det,distances[0][0]))
            if getattr(self,'debug_known_boxes',False) and len(matches)!=1:
                matches=[]
            if matches:
                _,det,residual=max(matches,key=lambda x:x[0])
                measurement=LandmarkMeasurement(self.landmark_target,self.landmarks[self.landmark_target].copy(),
                    camera_to_body(det.position),det.category,float(det.confidence),int(det.frame_id),float(det.stamp if det.stamp>=0 else now),
                    self.raw_pose.copy(),self.raw_stamp,self.alignment.context,residual,
                    source=det.source,category_source=det.category_source,geometry_supported=det.geometry_supported,
                    landmark_source='box_truth_debug' if getattr(self,'debug_known_boxes',False) else 'known_layout')
                if self.alignment_locked or self.alignment_readonly:
                    previous=self.landmark_evidence
                    if (self.alignment.qualified(measurement,now) and
                            (previous is None or (measurement.frame_id>previous.frame_id
                             and measurement.stamp>previous.stamp))):
                        self.landmark_evidence=measurement
                elif (self.alignment_allow_commit and measurement.frame_id>self.calibration_after_frame
                      and measurement.stamp>self.calibration_after_stamp):
                    self.landmark_evidence=measurement
                    self.alignment.offer(measurement,now,self.alignment_locked,self.alignment_allow_commit)
                corrected,height=self.alignment.corrected(self.raw_pose,self.raw_stamp,now,self.alignment.context)
                self.context_pose=self.estimated_pose=corrected;self.base_height=height
        self.detections = []
        self.visible_indices = set()
        if self.estimator_valid:
            for det in camera_detections:
                if (det.points < 12 or not np.isfinite(det.position).all()
                        or (det.source!='yolo_obb' and not qualified_measurement_source(det,getattr(self,'debug_known_boxes',False)))):
                    continue
                self.detections.append(BoxDetection(
                    det.category,camera_to_world(det.position,corrected,height),det.confidence,det.points,
                    det.pixel,det.obb,det.stamp,det.frame_id,det.label_offset,det.position.copy(),
                    source=det.source,category_source=det.category_source,geometry_supported=det.geometry_supported))
        self.zones = {cat:replace(observe_zone(self.detector.last_depth,corrected,cat,float(now),height),
                                  source=pose_source,epoch=self.epoch) for cat in HOME}
        # Geometry chooses identity. Physical Cargo.category never participates;
        # a changed observed label can therefore change the mission destination.
        candidates=[]
        for det in self.detections:
            if not qualified_measurement_source(det,getattr(self,'debug_known_boxes',False)):
                continue
            for cargo in self.cargo.cargo:
                if cargo.side != 0:
                    continue
                # Identity follows the calibrated XY map; measured Z remains
                # diagnostic and cannot select or veto the fixed grasp height.
                distance=float(np.linalg.norm(det.position[:2]-self.positions[cargo.index][:2]))
                if distance <= .60:
                    candidates.append((distance,cargo.index,det))
        candidates.sort(key=lambda entry:entry[0])
        used_cargo,used_det=set(),set()
        for distance,index,det in candidates:
            if index in used_cargo or id(det) in used_det:
                continue
            used_cargo.add(index);used_det.add(id(det))
            self.sources[index]='observed'
            self.last_seen[index]=float(det.stamp if det.stamp>=0 else now)
            self.categories[index]=det.category
            self.observations[index]=det
            self.visible_indices.add(index)
        return self.detections

    def set_position(self,c,position):
        """A release command is a search prior, never evidence of placement."""
        self.positions[c.index]=np.asarray(position,dtype=np.float64).copy()
        self.sources[c.index]='commanded'
        self.last_seen[c.index]=-1.
        self.observations.pop(c.index,None)
        self.visible_indices.discard(c.index)

    def category(self,c):
        return self.categories.get(c.index)

    def position(self,c):
        return self.positions.get(c.index,np.asarray(c.initial,dtype=np.float64)).copy()

    def fresh(self,c,now,max_age=VISION_MAX_AGE):
        seen=self.last_seen.get(c.index,-1.)
        return (self.estimator_valid and c.index in self.visible_indices and self.sources.get(c.index)=='observed' and
                self.category(c) is not None and seen>=0 and 0<=now-seen<=max_age)

    def observation(self,c,now):
        return self.observations.get(c.index) if self.fresh(c,now) else None

    def zone(self,category,now):
        obs=self.zones.get(category,ZoneObservation(None,0.,-1.,0.))
        if not self.estimator_valid or not obs.fresh(now):
            return ZoneObservation(None,obs.coverage,obs.stamp,0.)
        return obs

    def remember_zone(self,category,now,*,estimated_pose=None,frame_identity=None):
        pose = self.estimated_pose if estimated_pose is None else estimated_pose
        observation = (self.zone(category,now) if estimated_pose is None else
            observe_zone(self.detector.last_depth,pose,category,self.last_scan_time,self.base_height))
        if observation.level is None or not self.estimator_valid:
            return False
        self.zone_memories[category]=ZoneSupportMemory(observation,np.asarray(pose).copy(),category,
                                                      self.pose_source,self.epoch,frame_identity)
        return True

    def invalidate_zone(self,category):
        self.zone_memories.pop(category,None)

    def approach_zone(self,category,now,*,estimated_pose=None,current_pose=None,frame_identity=None):
        memory=self.zone_memories.get(category)
        pose = self.estimated_pose if estimated_pose is None else estimated_pose
        current=(self.zones.get(category,ZoneObservation(None,0.,-1.,0.)) if estimated_pose is None else
                 observe_zone(self.detector.last_depth,pose,category,self.last_scan_time,self.base_height))
        motion_ok=False
        motion_pose = pose if current_pose is None else current_pose
        if memory is not None and valid_estimate(motion_pose):
            delta=np.asarray(motion_pose)-memory.estimated_pose
            angle=(delta[2]+math.pi)%(2*math.pi)-math.pi
            motion_ok=np.linalg.norm(delta[:2])<=.25 and abs(angle)<=.15
        if (memory is None or memory.frame_identity != frame_identity or not motion_ok or not self.estimator_valid or now-self.last_scan_time>VISION_MAX_AGE or
                not memory.usable(self.detector.last_depth,pose,category,self.pose_source,
                                  self.epoch,now,current,self.base_height)):
            self.invalidate_zone(category)
            return ZoneObservation(None,current.coverage,current.stamp,0.,reason='support_memory_invalid')
        return memory.observation

    def snapshot(self):
        return [{'category':d.category,'position':[round(float(v),3) for v in d.position],
                 'camera_position':d.camera_position.tolist(),'confidence':round(d.confidence,3),
                 'points':d.points,'stamp':d.stamp,'frame_id':d.frame_id,'source':d.source,
                 'category_source':d.category_source,'geometry_supported':d.geometry_supported} for d in self.detections]

    def panel_jpeg(self) -> bytes:
        """Small side-by-side RGB-D and depth panel for the dashboard."""
        from PIL import Image, ImageDraw, ImageFont

        detector = self.detector
        rgb = detector.last_rgb.copy()
        depth = detector.last_depth
        h, w = depth.shape
        depth_rgb = np.zeros((h, w, 3), dtype=np.uint8)
        depth_rgb[:] = (4, 7, 12)
        valid = depth > 0.0
        if np.any(valid):
            t = np.clip((depth[valid] - 0.30) / 2.70, 0.0, 1.0)
            # near: warm red/orange; far: blue
            r = 255.0 * (1.0 - t) + 28.0 * t
            g = 90.0 * (1.0 - t) + 110.0 * t
            b = 40.0 * (1.0 - t) + 230.0 * t
            depth_rgb[valid] = np.stack([r, g, b], axis=1).astype(np.uint8)
        gap = 10
        header = 16
        canvas = Image.new("RGB", (w * 2 + gap, h + header), (8, 12, 18))
        canvas.paste(Image.fromarray(rgb), (0, header))
        canvas.paste(Image.fromarray(depth_rgb), (w + gap, header))
        draw = ImageDraw.Draw(canvas)
        try:
            font = ImageFont.load_default(size=9)
        except TypeError:  # older Pillow
            font = ImageFont.load_default()
        draw.text((2, 2), "DEBUG box truth / depth calibration / class bypassed" if getattr(self,'debug_known_boxes',False) else "RGB-D / YOLO OBB", fill=(150, 220, 240), font=font)
        draw.text((w + gap + 2, 2), "depth 0.3-3.0 m", fill=(150, 220, 240), font=font)
        for det in self.camera_detections:
            debug=det.source=='depth_geometry' and det.geometry_supported
            if not debug and det.confidence < 0.18:
                continue
            px, py = det.pixel
            if not (0 <= px < w and 0 <= py < h):
                continue
            color = (240,190,60) if debug else tuple(int(255 * c) for c in CATEGORY_RGBA[det.category][:3])
            for ox in (0, w + gap):
                cx, cy = ox + px, header + py
                draw.ellipse((cx - 4, cy - 4, cx + 4, cy + 4), outline=color, width=1)
                draw.line((cx - 7, cy, cx - 4, cy), fill=color)
                draw.line((cx + 4, cy, cx + 7, cy), fill=color)
            if debug or det.confidence >= 0.50:
                draw.text((px + 6, header + py - 4), 'depth/unknown' if debug else det.category[:4],
                          fill=color, font=font)
        import io
        out = io.BytesIO()
        canvas.save(out, format="JPEG", quality=82)
        return out.getvalue()


@dataclass(frozen=True)
class KnownBoxObservation:
    index: int
    category: str
    position: np.ndarray
    orientation: np.ndarray
    stamp: float
    source: str='box_truth_debug'
    category_source: str='box_truth_debug'
    confidence: None=None


class KnownBoxesWorld(PerceptionWorld):
    """Explicit box oracle; relative calibration still comes only from depth."""
    debug_known_boxes=True

    def _truth_observation(self,c,now):
        p=np.asarray(self.cargo.position(c),dtype=float)
        q=np.asarray(self.cargo.data.xquat[c.body_id],dtype=float).copy()
        if (p.shape!=(3,) or q.shape!=(4,) or not np.isfinite(p).all()
                or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1.)>.001
                or c.category not in HOME):
            return None
        if not np.isfinite(now):return None
        return KnownBoxObservation(c.index,c.category,p.copy(),q,float(now))

    def observation(self,c,now):
        return self._truth_observation(c,now)

    def position(self,c):
        obs=self._truth_observation(c,self.last_scan_time)
        return obs.position.copy() if obs is not None else np.full(3,np.nan)

    def category(self,c):
        obs=self._truth_observation(c,self.last_scan_time)
        return None if obs is None else obs.category

    def freeze_landmark(self,c,now=None):
        if c.side!=0 or c.deposited_zone or self._truth_observation(c,self.last_scan_time) is None:
            return False
        # Freeze this authorization's box-world references, never change them
        # as a consequence of a camera scan or a measured relative shift.
        for box in self.cargo.cargo:
            obs=self._truth_observation(box,self.last_scan_time)
            if obs is not None:
                point=obs.position.copy();point.flags.writeable=False
                self.landmarks[box.index]=point
        context=(self.pose_source,self.raw_generation,self.epoch)
        self.alignment.reset_authorization(self.raw_pose,self.raw_stamp,
                                           self.last_scan_time if now is None else now,context)
        self.landmark_evidence=None
        return True

    def _occupants(self,category,now,exclude=None):
        zx,zy=HOME[category];found=[]
        for c in self.cargo.cargo:
            if c.side!=0 or c is exclude:continue
            obs=self._truth_observation(c,now)
            if obs is None:return None
            if abs(obs.position[0]-zx)<.19 and abs(obs.position[1]-zy)<.19:
                found.append((c,obs))
        return sorted(found,key=lambda pair:pair[1].position[2])

    def zone(self,category,now):
        occupants=self._occupants(category,now)
        unknown=lambda reason:ZoneObservation(None,0.,now,0.,reason=reason,source='box_truth_debug',epoch=self.epoch)
        if occupants is None:return unknown('invalid_box_truth')
        if not occupants:return ZoneObservation(0,1.,now,1.,source='box_truth_debug',epoch=self.epoch)
        if len(occupants)>2:return unknown('unsupported_occupancy')
        previous=None
        for level,(_,obs) in enumerate(occupants):
            if (_quat_rotate(obs.orientation,[0.,0.,1.])[2]<.95
                    or abs(obs.position[2]-(.101+level*.20))>.015
                    or (previous is not None and np.linalg.norm(obs.position[:2]-previous.position[:2])>.055)):
                return unknown('unsupported_box_truth')
            previous=obs
        support=previous.position+_quat_rotate(previous.orientation,[0.,0.,.10])
        return ZoneObservation(len(occupants),1.,now,1.,support,source='box_truth_debug',epoch=self.epoch)

    def approach_zone(self,category,now,**kwargs):return self.zone(category,now)
    def remember_zone(self,category,now,**kwargs):return self.zone(category,now).level is not None

    def placement_supported(self,c,category,target_z,now):
        obs=self._truth_observation(c,now)
        if (obs is None or c.side!=0 or c.index in self.cargo.grasp_active
                or any(self.cargo.data.eq_active[eq] for (side,index),eq in self.cargo.grasp_eq.items() if index==c.index)
                or obs.category!=category or abs(obs.position[2]-target_z)>.015
                or _quat_rotate(obs.orientation,[0.,0.,1.])[2]<.95):return False
        zx,zy=HOME[category]
        if abs(obs.position[0]-zx)>=.19 or abs(obs.position[1]-zy)>=.19:return False
        if abs(target_z-.101)<=.015:return True
        lower=self._occupants(category,now,exclude=c)
        return bool(lower and any(abs(other.position[2]-.101)<=.015
            and abs(obs.position[2]-other.position[2]-.20)<=.015
            and np.linalg.norm(obs.position[:2]-other.position[:2])<=.055
            and _quat_rotate(other.orientation,[0.,0.,1.])[2]>=.95 for _,other in lower))

    def snapshot(self):
        out=[]
        for c in self.cargo.cargo:
            obs=self._truth_observation(c,self.last_scan_time)
            if obs is not None:
                out.append(dict(index=obs.index,category=obs.category,position=obs.position.tolist(),
                    orientation=obs.orientation.tolist(),stamp=obs.stamp,confidence=None,
                    source=obs.source,category_source=obs.category_source,frame='world',
                    calibration_source='depth_geometry'))
        return out
