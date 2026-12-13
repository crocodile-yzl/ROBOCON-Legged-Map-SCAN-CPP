"""Supported cube geometry / arm reach / alignment regression contracts."""
import json
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
import numpy as np
import mujoco
from sim import perception,arms
from sim.config import SCENE,ARM_CUP_OFFSET,ARM_PICK_STAND_OFFSET,ARM_PICK_SIDE_OFFSET
from sim.yolo_detector import OBB,CLASS_CATEGORIES
FIXTURE=Path(__file__).parent/'fixtures/grasp_height'

def fixture():
 meta=json.loads((FIXTURE/'clipped_medicine.json').read_text())
 boxes=[OBB(x['cx'],x['cy'],x['w'],x['h'],x['angle'],x['confidence'],CLASS_CATEGORIES.index(x['category'])) for x in meta['obbs']]
 return np.load(FIXTURE/'clipped_medicine.npz')['depth'],boxes,np.array(meta['expected_optical'])

def synthetic(cubes, floor=False):
 """Analytic axial RGB-D oracle: rays against physical 200 mm cubes."""
 h,w=360,640;v,u=np.mgrid[:h,:w];fx,fy,cx,cy=perception.camera_intrinsics(w,h)
 optical=np.stack(((u-cx)/fx,(v-cy)/fy,np.ones((h,w))),axis=-1)
 origin=perception.camera_to_body(np.zeros(3));rays=perception.camera_to_body(optical)-origin
 depth=np.full((h,w),np.inf)
 for center in cubes:
  center=np.asarray(center)
  with np.errstate(divide='ignore',invalid='ignore'):
   t0=(center-.1-origin)/rays;t1=(center+.1-origin)/rays
  enter=np.max(np.minimum(t0,t1),axis=2);leave=np.min(np.maximum(t0,t1),axis=2)
  depth=np.minimum(depth,np.where((enter>0)&(leave>=enter),enter,np.inf))
 if floor:
  with np.errstate(divide='ignore',invalid='ignore'): t=(-.26-origin[2])/rays[:,:,2]
  depth=np.minimum(depth,np.where(t>0,t,np.inf))
 depth[~np.isfinite(depth)]=3.
 return depth

def seed(center,axis=0,category=0,confidence=.9):
 point=np.array(center,dtype=float);point[axis]+=-.1 if axis==0 else .1
 p=perception.project_optical(perception.body_to_camera(point))
 return OBB(*p,18,18,0,confidence,category)

class GraspGeometryTests(unittest.TestCase):
 def test_complete_single_face_and_adjacent_faces_four_classes(self):
  for category in range(4):
   for center in ([.7,-.18,-.16],[1.25,-.28,-.16]):
    depth=synthetic([center]);boxes=[seed(center,0,category),seed(center,1,category)]
    for visible in (boxes[:1],boxes):
     found=perception.reconstruct_cube_detections(visible,depth)
     self.assertEqual(len(found),1,(category,center,len(visible)))
     np.testing.assert_allclose(perception.camera_to_body(found[0].position),center,atol=.004)
 def test_floor_intersection_does_not_expand_face(self):
  center=[.7,-.18,-.16];depth=synthetic([center],floor=True)
  found=perception.reconstruct_cube_detections([seed(center)],depth)
  self.assertEqual(len(found),1)
  np.testing.assert_allclose(perception.camera_to_body(found[0].position),center,atol=.004)
 def test_missing_sparse_and_unbounded_plane_cannot_authorize_grasp(self):
  box=seed([.7,-.18,-.16])
  for depth in (np.full((360,640),np.nan),np.full((360,640),.8)):
   self.assertEqual(perception.reconstruct_cube_detections([box],depth),[])
  depth=synthetic([[.7,-.18,-.16]]);depth[::2]=np.nan
  self.assertEqual(perception.reconstruct_cube_detections([box],depth),[])
 def test_missing_or_foreground_occluded_top_is_not_a_top_edge(self):
  center=[.7,-.18,-.16];depth=synthetic([center],floor=True)
  body=perception.camera_to_body(perception.optical_cloud(depth))
  for cut in (.003,.01,.025):
   for foreground in (False,True):
    changed=depth.copy();mask=body[:,:,2]>-.06-cut
    changed[mask]=np.where(mask,depth*.85,np.nan)[mask] if foreground else np.nan
    self.assertEqual(perception.reconstruct_cube_detections([seed(center),seed(center,1)],changed),[])
 def test_coplanar_and_category_mismatch_do_not_fuse(self):
  center=[.7,-.18,-.16];depth=synthetic([center]);cloud=perception.optical_cloud(depth)
  first=perception._depth_face(seed(center),depth,cloud)
  coplanar=perception._depth_face(seed(center,0,1),depth,cloud)
  other=perception._depth_face(seed(center,1,1),depth,cloud)
  self.assertIsNone(perception._paired_center(first,coplanar,depth.shape))
  self.assertIsNone(perception._paired_center(first,other,depth.shape))
 def test_neighbors_cannot_create_midpoint_cube(self):
  centers=[[.7,-.18,-.16],[.7,.08,-.16]];depth=synthetic(centers)
  boxes=[seed(c) for c in centers]
  found=perception.reconstruct_cube_detections(boxes,depth)
  self.assertEqual(len(found),2)
  for detection in found:
   body=perception.camera_to_body(detection.position)
   self.assertLess(min(np.linalg.norm(body-c) for c in centers),.004)
 def test_invalid_highest_depth_cannot_promote_lower_face_or_hide_other_cube(self):
  centers=[[.7,-.18,-.16],[.7,.20,-.16]];depth=synthetic(centers)
  high=seed(centers[0],1,2,.95);low=seed(centers[0],0,2,.7)
  # Remove depth only under the highest-confidence side-label ROI. The other
  # face still geometrically locates this cube; a separate cube remains valid.
  x,y=int(high.cx),int(high.cy);depth[y-9:y+10,x-9:x+10]=np.nan
  cloud=perception.optical_cloud(depth)
  self.assertIsNone(perception._depth_face(high,depth,cloud))
  self.assertIsNotNone(perception._depth_face(low,depth,cloud))
  other=seed(centers[1],0,0,.6)
  found=perception.reconstruct_cube_detections([high,low,other],depth)
  self.assertEqual(len(found),1)
  self.assertEqual(found[0].category,'tool')
  np.testing.assert_allclose(perception.camera_to_body(found[0].position),centers[1],atol=.004)
 def test_invalid_primary_inside_boundary_outside_and_clipped_support(self):
  from scipy.spatial import ConvexHull
  center=np.array([0.,0.,.8]);x,y=np.meshgrid(np.linspace(-.1,.1,15),np.linspace(-.1,.1,15))
  complete=np.column_stack([x.ravel(),y.ravel(),np.full(x.size,.7)])
  def box(point,category=2):
   return OBB(*perception.project_optical(point),8,8,0,.95,category)
  for category in (0,2):
   for cloud in (complete,complete[complete[:,0]<=0],complete[:2]):
    support=[NS(cloud=cloud)]
    for point in ([0.,0.,.7],[.1,.1,.7],[.09,.08,.7]):
     self.assertTrue(perception._invalid_primary_over_cube([box(point,category)],center,support,(360,640)))
    self.assertFalse(perception._invalid_primary_over_cube([box([.4,0.,.7],category)],center,support,(360,640)))
  partial=complete[complete[:,0]<=0];points=np.concatenate((partial,2*center-partial))
  pixels=points[:,:2]/points[:,2,None];hull=ConvexHull(pixels)
  point=np.array([.09,.08,.7]);projected=point[:2]/point[2]
  self.assertFalse(np.all(hull.equations[:,:2]@projected+hull.equations[:,2]<=0.))
  # The circumsphere fallback catches this real reflection-underbound point.
  self.assertTrue(perception._invalid_primary_over_cube([box(point)],center,[NS(cloud=partial)],(360,640)))
 def test_invalid_primary_nan_cube_with_twelve_background_pixels_cannot_promote(self):
  centers=[np.array([.7,-.18,-.16]),np.array([.7,.20,-.16])]
  depth=synthetic(centers);point=np.array([.6,-.081,-.23425])
  pixel=perception.project_optical(perception.body_to_camera(point))
  yy,xx=np.mgrid[:360,:640]
  roi=(abs(xx-pixel[0])<18*.36)&(abs(yy-pixel[1])<18*.36)
  depth[roi&(depth<2.8)]=np.nan
  self.assertEqual(int(roi.sum()),169)
  self.assertEqual(int(np.count_nonzero(roi&np.isfinite(depth))),12)
  low=seed(centers[0],0,2,.7);other=seed(centers[1],0,0,.6)
  for category in (0,2):
   high=OBB(*pixel,18,18,0,.95,category)
   self.assertIsNone(perception._depth_face(high,depth,perception.optical_cloud(depth)))
   for order in ((high,low,other),(other,low,high)):
    with self.subTest(category=category,high_first=order[0] is high):
     found=perception.reconstruct_cube_detections(order,depth)
     self.assertEqual(len(found),1)
     self.assertEqual(found[0].category,'tool')
     np.testing.assert_allclose(perception.camera_to_body(found[0].position),centers[1],atol=.004)
 def test_independent_depth_requires_coverage_all_far_and_spatial_extent(self):
  center=np.array([0.,0.,.8])
  support=[NS(cloud=np.array([[-.1,-.1,.7],[.1,-.1,.7],[.1,.1,.7],[-.1,.1,.7]]))]
  high=OBB(320,180,8,8,0,.95,0)
  def rejects(depth,box=high):
   return perception._invalid_primary_over_cube([box],center,support,depth.shape,perception.optical_cloud(depth))
  # The fixed inner ROI is 5x5: 19/25 is insufficient, 20/25 is exactly .80.
  for count,expected in ((19,True),(20,False),(25,False)):
   depth=np.full((360,640),np.nan)
   pixels=np.array([(y,x) for y in range(178,183) for x in range(318,323)])
   depth[tuple(pixels[:count].T)]=1.2
   self.assertEqual(rejects(depth),expected,count)
  # Even a single on-cube point prevents a fully finite far-background ROI
  # from proving independent ownership; a distance percentile misses this.
  depth[180,320]=.7
  self.assertTrue(rejects(depth))
  # A complete ROI still needs twelve samples.
  self.assertTrue(rejects(np.full((360,640),1.2),OBB(320,180,4,4,0,.95,0)))
  # Distant pixels dispersed across the ROI do not replace missing coverage.
  depth=np.full((360,640),np.nan);depth[174:187:3,314:327:3]=1.2
  self.assertTrue(rejects(depth,OBB(320,180,20,20,0,.95,0)))
  # A heavily image-clipped ROI can be fully finite but cannot establish the
  # required extent across the original box's two local axes.
  self.assertTrue(rejects(np.full((20,20),1.2),OBB(10,10,80,20,0,.95,0)))
  for z in (.4,1.2):
   depth=np.full((360,640),np.nan);depth[172:189,312:329]=z
   self.assertFalse(rejects(depth,OBB(320,180,20,20,0,.95,0)))
 def test_overlapping_projection_neighbor_excluded_only_with_depth_evidence(self):
  center=np.array([0.,0.,.8]);support=[NS(cloud=np.array([[-.1,-.1,.7],[.1,-.1,.7],[.1,.1,.7],[-.1,.1,.7]]))]
  high=OBB(320,180,20,20,0,.95,0);depth=np.full((360,640),np.nan)
  # No depth means overlapping boxes cannot be disambiguated: return unknown.
  self.assertTrue(perception._invalid_primary_over_cube([high],center,support,depth.shape,perception.optical_cloud(depth)))
  depth[172:189,312:329]=.40
  # Finite foreground neighbor depth excludes it from the independently
  # supported farther cube. This cannot globally discard the whole frame.
  self.assertFalse(perception._invalid_primary_over_cube([high],center,support,depth.shape,perception.optical_cloud(depth)))
  depth[172:189,312:329]=np.nan;depth[180,312:329]=.7
  self.assertTrue(perception._invalid_primary_over_cube([high],center,support,depth.shape,perception.optical_cloud(depth)))
 def test_independent_depth_needs_valid_far_raw_center(self):
  center=np.array([0.,0.,.8])
  support=[NS(cloud=np.array([[-.1,-.1,.7],[.1,-.1,.7],[.1,.1,.7],[-.1,.1,.7]]))]
  high=OBB(320,180,20,20,0,.95,0)
  for z in (.4,1.2):
   depth=np.full((360,640),np.nan);depth[172:189,312:329]=z
   cloud=perception.optical_cloud(depth)
   self.assertFalse(perception._invalid_primary_over_cube([high],center,support,depth.shape,cloud))
   # 224/225 finite inner pixels remain far and span the entire ROI, but
   # missing depth at the raw center cannot prove independent ownership.
   depth[180,320]=np.nan
   self.assertTrue(perception._invalid_primary_over_cube([high],center,support,depth.shape,perception.optical_cloud(depth)))
  # A nearest-center sample beyond the original image is also unknown.
  fx,fy,cx,cy=perception.camera_intrinsics(640,360)
  edgecenter=np.array([(640-cx)/fx*.8,0.,.8])
  edgesupport=[NS(cloud=support[0].cloud+edgecenter-center)]
  edge=OBB(640,180,20,20,0,.95,0);depth=np.full((360,640),1.2)
  self.assertTrue(perception._invalid_primary_over_cube([edge],edgecenter,edgesupport,depth.shape,perception.optical_cloud(depth)))
 def test_replay_clipped_two_faces_both_orders(self):
  depth,boxes,expected=fixture()
  for order in (boxes,boxes[::-1]):
   found=perception.reconstruct_cube_detections(order,depth)
   self.assertEqual(len(found),1)
   np.testing.assert_allclose(found[0].position,expected,atol=.003)
 def test_invalid_primary_nonpositive_and_nearclip_depth_cannot_promote(self):
  centers=[np.array([.7,-.18,-.16]),np.array([.7,.20,-.16])]
  low=seed(centers[0],0,2,.7);other=seed(centers[1],0,0,.6)
  for invalid in (0.,-.1,.08):
   for category in (0,2):
    high=seed(centers[0],1,category,.95);depth=synthetic(centers)
    x,y=int(high.cx),int(high.cy);depth[y-9:y+10,x-9:x+10]=invalid
    self.assertIsNone(perception._depth_face(high,depth,perception.optical_cloud(depth)))
    for order in ((high,low,other),(other,low,high)):
     with self.subTest(depth=invalid,category=category,high_first=order[0] is high):
      found=perception.reconstruct_cube_detections(order,depth)
      self.assertEqual(len(found),1)
      self.assertEqual(found[0].category,'tool')
      np.testing.assert_allclose(perception.camera_to_body(found[0].position),centers[1],atol=.004)
 def test_independent_depth_validity_matches_strict_nearclip(self):
  center=np.array([0.,0.,.8]);support=[NS(cloud=np.array([[-.1,-.1,.7],[.1,-.1,.7],[.1,.1,.7],[-.1,.1,.7]]))]
  high=OBB(320,180,20,20,0,.95,0)
  for z,unknown in ((-.1,True),(0.,True),(np.nextafter(.08,0.),True),(.08,True),(np.nextafter(.08,1.),False),(.4,False),(1.2,False)):
   with self.subTest(z=z):
    depth=np.full((360,640),np.nan);depth[172:189,312:329]=z
    self.assertEqual(perception._invalid_primary_over_cube([high],center,support,depth.shape,perception.optical_cloud(depth)),unknown)
  # The valid center cannot hide an invalid-depth majority in the ROI.
  depth=np.full((360,640),0.);depth[180,320]=1.2
  self.assertTrue(perception._invalid_primary_over_cube([high],center,support,depth.shape,perception.optical_cloud(depth)))
 def test_feasibility_rejects_clamped_ik_and_checks_hover(self):
  model=mujoco.MjModel.from_xml_path(str(SCENE));data=mujoco.MjData(model);controller=arms.ArmController(model,data)
  controller.cup_world=lambda *a: self.fail('truth cup in feasibility')
  self.assertFalse(controller.body_path_feasible(-1,[.553,-.208,-.142]))
  self.assertTrue(controller.body_path_feasible(-1,[.48,-.18,-.16]))
 def test_wide_lip_contact_plane_coincides_with_site(self):
  model=mujoco.MjModel.from_xml_path(str(SCENE))
  for tag in ('L','R'):
   site=model.site('arm_'+tag+'_cup_site').id
   for part in ('base','rim','stem','bellows'):
    geom=model.geom('arm_'+tag+'_cup_'+part+'_geom').id
    bottom=model.geom_pos[geom,2]-model.geom_size[geom,1]
    self.assertGreaterEqual(bottom,-ARM_CUP_OFFSET-1e-10)
    if part=='rim':self.assertAlmostEqual(bottom,model.site_pos[site,2],places=10)
if __name__=='__main__':unittest.main()
