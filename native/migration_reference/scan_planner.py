"""SCAN-Planner: spatial collision-aware local planning for the S-Dog base.

A MuJoCo-native adaptation of *SCAN-Planner: Spatial Collision-Aware Local
Planning for Route-Guided Long-Range Quadruped Navigation* (Zheng et al.,
2026).  The three ingredients of the paper are implemented here:

1. **Yaw-aware twin-cylinder footprint.**  The elongated body is covered by
   two vertical cylinders offset along the heading.  Whole-body collision is
   evaluated with sparse point queries inside an inflated 3-D occupancy
   voxel map instead of an isotropic disc.
2. **Projected A* on a ground-following surface.**  The search runs on the
   interpolated field height surface; the cost is penalised by the local
   z-gradient (``z-gradient suppression``) so the planner goes *around*
   obstacles horizontally instead of climbing over them, while keeping the
   body height stable.
3. **Robot-centric sliding map, boundary fallback and yaw-aware local
   execution.**  Online collision checks are cropped to a window around the
   robot; when the local window offers no feasible steering the follower
   brakes and reports a stall so the mission replans, and a dead-end that
   survives re-planning falls back to the reverse boundary direction.

The public surface (``PathPlan`` / ``plan`` / ``command``) matches the old
occupancy-grid navigator, so the mission code only changes its imports.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import binary_dilation

from .config import ROBOT_RADIUS

# Terrain that the robot may stand on / follow.  Used only to build the
# ground-following height surface, never to block the search.
WALKABLE_PREFIXES = (
    "ground", "arena", "extra_area_floor", "start_zone", "extra_start_zone",
    "extra_storage", "extra_home", "gravel_", "wood_", "tire_ring", "L_pile",
    "stepping_stones_", "stairs_", "platform_", "ramp_", "bridge", "big_slope",
    "crossbar",
)
# Geometry that the body must not intersect (walls, bars, frames, pits).
BLOCKING_PREFIXES = ("extra_wall", "extra_bar", "high_wall", "limit_frame", "pit_wall", "pit_separator")

# Vertical band swept by the body + legs while walking.  A blocking geom only
# matters when its vertical span overlaps this band, which is what makes the
# planner 3-D aware instead of a pure floor plan.
BODY_BAND = (0.02, 0.62)
HEADINGS = 8            # yaw bins for the projected A*
TURN_COST = 0.08        # metres-equivalent per yaw bin change
Z_GRAD_WEIGHT = 0.55    # cost multiplier per unit slope
MAX_SLOPE = 1.25        # steeper than ~51 deg is not followed horizontally
MAX_EXPANSIONS = 120000


@dataclass
class PathPlan:
    points: list[tuple[float, float]]
    length: float
    ok: bool = True
    yaw_aware: bool = True


def _geom_aabb(model, data, gid):
    """Axis-aligned bounds of a geom in the current data pose."""
    import mujoco

    gtype = model.geom_type[gid]
    pos = data.geom_xpos[gid]
    mat = data.geom_xmat[gid].reshape(3, 3)
    size = model.geom_size[gid]
    if gtype == mujoco.mjtGeom.mjGEOM_BOX:
        return pos - np.abs(mat) @ size, pos + np.abs(mat) @ size
    if gtype in (mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_CAPSULE):
        return pos - np.abs(mat) @ np.array([size[0], size[0], size[1]]), \
            pos + np.abs(mat) @ np.array([size[0], size[0], size[1]])
    if gtype == mujoco.mjtGeom.mjGEOM_SPHERE:
        return pos - size[0], pos + size[0]
    if gtype == mujoco.mjtGeom.mjGEOM_MESH:
        adr = model.mesh_vertadr[model.geom_dataid[gid]]
        count = model.mesh_vertnum[model.geom_dataid[gid]]
        verts = model.mesh_vert[adr:adr + count] @ mat.T + pos
        return verts.min(axis=0), verts.max(axis=0)
    return pos, pos


def _bar_aabb(model,data,gid):
    """Read true bar bounds despite numpy-int / MuJoCo-enum membership asymmetry."""
    import mujoco
    kind=int(model.geom_type[gid])
    if kind in (int(mujoco.mjtGeom.mjGEOM_CYLINDER),int(mujoco.mjtGeom.mjGEOM_CAPSULE)):
        radius,half_length=map(float,model.geom_size[gid,:2])
        if kind==int(mujoco.mjtGeom.mjGEOM_CAPSULE):
            half_length+=radius
        extent=np.abs(data.geom_xmat[gid].reshape(3,3))@np.array([radius,radius,half_length])
        center=data.geom_xpos[gid]
        return center-extent,center+extent
    return _geom_aabb(model,data,gid)


class TwinCylinder:
    """Yaw-aware two-disc body model used for whole-body collision checks.

    The S-Dog body is 0.30 m long, 0.29 m wide at the hips and its feet swing
    to roughly 0.43 m from the origin.  Two cylinders of radius ``radius``
    with centres at ``+/-offset`` along the heading cover that footprint far
    more faithfully than one disc: the robot stays narrow laterally (tight
    gates) while remaining long longitudinally (bars and posts).
    """

    def __init__(self, radius: float = 0.235, offset: float = 0.15):
        self.radius = float(radius)
        self.offset = float(offset)

    @property
    def reach(self) -> float:
        return self.offset + self.radius

    def samples(self) -> np.ndarray:
        pts = []
        for centre in (-self.offset, self.offset):
            pts.append((centre, 0.0))
            for ring, count in ((0.45, 8), (1.0, 18)):
                for k in range(count):
                    angle = 2.0 * math.pi * k / count
                    pts.append((centre + ring * self.radius * math.cos(angle),
                                ring * self.radius * math.sin(angle)))
        return np.asarray(pts, dtype=np.float64)


class SpatialMap:
    """Inflated 3-D occupancy voxels + ground-following height surface.

    ``occupancy`` is a true voxel grid ``(nz, nx, ny)`` of the blocking field
    geometry.  ``blocked_body`` folds that volume into the band the walking
    robot actually sweeps, which keeps per-node collision queries cheap while
    still ignoring geometry that is entirely above the body (overhangs) or
    entirely below it (painted lines).
    """

    def __init__(self, model, data, resolution: float = 0.10, dz: float = 0.10,
                 zmin: float = -0.05, zmax: float = 1.15):
        import mujoco

        mujoco.mj_forward(model, data)
        self.mujoco = mujoco
        self.res = float(resolution)
        self.x0, self.x1 = -7.00, 14.00
        self.y0, self.y1 = -2.92, 2.92
        self.nx = int(round((self.x1 - self.x0) / self.res)) + 1
        self.ny = int(round((self.y1 - self.y0) / self.res)) + 1
        self.z0 = zmin
        self.dz = dz
        self.nz = int(round((zmax - zmin) / dz)) + 1
        self.occupancy = np.zeros((self.nz, self.nx, self.ny), dtype=bool)
        self.blocked_body = np.zeros((self.nx, self.ny), dtype=bool)
        self.bar_body = np.zeros_like(self.blocked_body)
        self.nonbar_body = np.zeros_like(self.blocked_body)
        self.bar_aabbs = []
        self.height = np.zeros((self.nx, self.ny), dtype=np.float64)
        self.cover = np.zeros((self.nx, self.ny), dtype=bool)
        self._build_occupancy(model, data)
        self._build_height(model, data)
        gy, gx = np.gradient(self.height, self.res)
        self.slope = np.hypot(gx, gy)

    # ------------------------------------------------------------------ build
    def _build_occupancy(self, model, data):
        mujoco = self.mujoco
        band_lo, band_hi = BODY_BAND
        for gid in range(model.ngeom):
            if model.geom_group[gid] != 0:
                continue
            name = model.geom(gid).name or ""
            if not name.startswith(BLOCKING_PREFIXES):
                continue
            is_bar = name.startswith("extra_bar")
            lo, hi = _bar_aabb(model,data,gid) if is_bar else _geom_aabb(model, data, gid)
            if hi[2] < 0.10:                     # paint / ground marks
                continue
            if hi[2] < band_lo or lo[2] > band_hi:
                continue                          # outside the swept body band
            if is_bar:
                self.bar_aabbs.append((lo[:2].copy(), hi[:2].copy()))
                i0, i1 = self._tight_axis(lo[0], hi[0], self.x0, self.nx)
                j0, j1 = self._tight_axis(lo[1], hi[1], self.y0, self.ny)
            else:
                i0 = max(0, int(np.floor((lo[0] - self.x0) / self.res)))
                i1 = min(self.nx - 1, int(np.ceil((hi[0] - self.x0) / self.res)))
                j0 = max(0, int(np.floor((lo[1] - self.y0) / self.res)))
                j1 = min(self.ny - 1, int(np.ceil((hi[1] - self.y0) / self.res)))
            if i1 < i0 or j1 < j0:
                continue
            k0 = max(0, int(np.floor((max(lo[2], band_lo) - self.z0) / self.dz)))
            k1 = min(self.nz - 1, int(np.ceil((min(hi[2], band_hi) - self.z0) / self.dz)))
            self.occupancy[k0:k1 + 1, i0:i1 + 1, j0:j1 + 1] = True
            self.blocked_body[i0:i1 + 1, j0:j1 + 1] = True
            provenance = self.bar_body if is_bar else self.nonbar_body
            provenance[i0:i1 + 1, j0:j1 + 1] = True

    def _tight_axis(self, low, high, origin, count):
        first = int(math.ceil((low-origin)/self.res-1e-10))
        last = int(math.floor((high-origin)/self.res+1e-10))
        if first > last:
            first = last = int(round(((low+high)*.5-origin)/self.res))
        return max(0, first), min(count-1, last)

    def _build_height(self, model, data):
        mujoco = self.mujoco
        xs = self.x0 + self.res * np.arange(self.nx)
        ys = self.y0 + self.res * np.arange(self.ny)
        for gid in range(model.ngeom):
            if model.geom_group[gid] != 0:
                continue
            name = model.geom(gid).name or ""
            if not name.startswith(WALKABLE_PREFIXES):
                continue
            gtype = model.geom_type[gid]
            pos = data.geom_xpos[gid]
            mat = data.geom_xmat[gid].reshape(3, 3)
            size = model.geom_size[gid]
            if gtype == mujoco.mjtGeom.mjGEOM_PLANE:
                self.height[:] = max(float(pos[2]), float(self.height.min()))
                self.cover[:] = True
                continue
            if gtype == mujoco.mjtGeom.mjGEOM_BOX:
                lo, hi = _geom_aabb(model, data, gid)
                i0 = max(0, int(np.floor((lo[0] - self.x0) / self.res)))
                i1 = min(self.nx - 1, int(np.ceil((hi[0] - self.x0) / self.res)))
                j0 = max(0, int(np.floor((lo[1] - self.y0) / self.res)))
                j1 = min(self.ny - 1, int(np.ceil((hi[1] - self.y0) / self.res)))
                if i1 < i0 or j1 < j0:
                    continue
                px = xs[i0:i1 + 1][:, None] - pos[0]
                py = ys[j0:j1 + 1][None, :] - pos[1]
                lx = math.cos(-math.atan2(mat[1, 0], mat[0, 0])) * px \
                    - math.sin(-math.atan2(mat[1, 0], mat[0, 0])) * py
                ly = math.sin(-math.atan2(mat[1, 0], mat[0, 0])) * px \
                    + math.cos(-math.atan2(mat[1, 0], mat[0, 0])) * py
                inside = (np.abs(lx) <= size[0]) & (np.abs(ly) <= size[1])
                # Conservative top of a rotated box: worst-case z corner.
                top = float(pos[2] + np.abs(mat[2]) @ size)
                patch = self.height[i0:i1 + 1, j0:j1 + 1]
                patch[inside] = np.maximum(patch[inside], top)
                self.cover[i0:i1 + 1, j0:j1 + 1] |= inside
                continue
            if gtype == mujoco.mjtGeom.mjGEOM_MESH:
                lo, hi = _geom_aabb(model, data, gid)
                if hi[2] - lo[2] < 0.04 and (hi[0] - lo[0]) * (hi[1] - lo[1]) < 0.05:
                    continue                       # decorative pebbles / planks
                adr = model.mesh_vertadr[model.geom_dataid[gid]]
                count = model.mesh_vertnum[model.geom_dataid[gid]]
                verts = model.mesh_vert[adr:adr + count] @ mat.T + pos
                fadr = model.mesh_faceadr[model.geom_dataid[gid]]
                fnum = model.mesh_facenum[model.geom_dataid[gid]]
                faces = model.mesh_face[fadr:fadr + fnum]
                for tri in faces:
                    self._raster_triangle(verts[tri[:3]], xs, ys)

    def _raster_triangle(self, tri, xs, ys):
        ax, ay = tri[0, 0], tri[0, 1]
        bx, by = tri[1, 0], tri[1, 1]
        cx, cy = tri[2, 0], tri[2, 1]
        den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(den) < 1e-9:
            return                                 # vertical or degenerate
        i0 = max(0, int(np.floor((min(ax, bx, cx) - self.x0) / self.res)))
        i1 = min(self.nx - 1, int(np.ceil((max(ax, bx, cx) - self.x0) / self.res)))
        j0 = max(0, int(np.floor((min(ay, by, cy) - self.y0) / self.res)))
        j1 = min(self.ny - 1, int(np.ceil((max(ay, by, cy) - self.y0) / self.res)))
        if i1 < i0 or j1 < j0:
            return
        px = xs[i0:i1 + 1][:, None]
        py = ys[j0:j1 + 1][None, :]
        w0 = ((by - cy) * (px - cx) + (cx - bx) * (py - cy)) / den
        w1 = ((cy - ay) * (px - cx) + (ax - cx) * (py - cy)) / den
        w2 = 1.0 - w0 - w1
        inside = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
        if not inside.any():
            return
        z = w0 * tri[0, 2] + w1 * tri[1, 2] + w2 * tri[2, 2]
        patch = self.height[i0:i1 + 1, j0:j1 + 1]
        patch[inside] = np.maximum(patch[inside], z[inside])
        self.cover[i0:i1 + 1, j0:j1 + 1] |= inside

    # ------------------------------------------------------------------ query
    def to_cell(self, x: float, y: float) -> tuple[int, int]:
        i = int(round((x - self.x0) / self.res))
        j = int(round((y - self.y0) / self.res))
        return int(np.clip(i, 0, self.nx - 1)), int(np.clip(j, 0, self.ny - 1))

    def to_world(self, i: int, j: int) -> tuple[float, float]:
        return self.x0 + i * self.res, self.y0 + j * self.res

    def height_at(self, i: int, j: int) -> float:
        return float(self.height[i, j])

    def slope_at(self, i: int, j: int) -> float:
        return float(self.slope[i, j])

    def snapshot(self):
        return {
            "x0": self.x0, "x1": self.x1, "y0": self.y0, "y1": self.y1,
            "res": self.res, "nx": self.nx, "ny": self.ny, "nz": self.nz,
            "dz": self.dz,
            "blocked": [[int(i), int(j)] for i, j in zip(*np.where(self.blocked_body))],
        }


class ScanPlanner:
    """Projected A* + yaw-aware twin-cylinder collision checking."""

    def __init__(self, model, data, resolution: float = 0.10):
        self.map = SpatialMap(model, data, resolution)
        self.body = TwinCylinder(radius=0.235, offset=0.15)
        local = self.body.samples()
        self._local = local
        self._di = []
        self._dj = []
        self._span = []
        for k in range(HEADINGS):
            yaw = 2.0 * math.pi * k / HEADINGS
            c, s = math.cos(yaw), math.sin(yaw)
            dx = local[:, 0] * c - local[:, 1] * s
            dy = local[:, 0] * s + local[:, 1] * c
            di = np.round(dx / self.map.res).astype(np.int32)
            dj = np.round(dy / self.map.res).astype(np.int32)
            # Merge duplicates so every cell is queried exactly once.
            flat = np.unique(np.stack([di, dj], axis=1), axis=0)
            self._di.append(flat[:, 0])
            self._dj.append(flat[:, 1])
            self._span.append((int(flat[:, 0].min()), int(flat[:, 0].max()),
                               int(flat[:, 1].min()), int(flat[:, 1].max())))
        # Structuring elements: the twin-cylinder footprint at each yaw bin.
        # Dilating the voxel projection with these gives the yaw-aware
        # configuration space used by the global search in O(1) per node.
        self._mask = [self._footprint_kernel(k) for k in range(HEADINGS)]
        self.nx = self.map.nx
        self.ny = self.map.ny
        self._bar_heads = self._bar_heading_grids()
        self.stats = {
            "plans": 0, "failures": 0, "expanded": 0, "last_expanded": 0,
            "last_ms": 0.0, "footprint_queries": 0, "replans": 0,
            "local_checks": 0, "local_blocked": 0, "dead_ends": 0,
        }

    # ---------------------------------------------------------------- helpers
    def _footprint_kernel(self, k: int) -> np.ndarray:
        """Cells the twin-cylinder footprint covers at yaw bin ``k``."""
        radius = self.body.radius
        offset = self.body.offset
        res = self.map.res
        reach = offset + radius
        r = int(math.ceil(reach / res)) + 1
        yaw = 2.0 * math.pi * k / HEADINGS
        centres = ((offset * math.cos(yaw), offset * math.sin(yaw)),
                   (-offset * math.cos(yaw), -offset * math.sin(yaw)))
        di = np.arange(-r, r + 1)
        gx, gy = np.meshgrid(di, di, indexing="ij")
        mask = np.zeros((2 * r + 1, 2 * r + 1), dtype=bool)
        for cx, cy in centres:
            mask |= np.hypot(gx * res - cx, gy * res - cy) <= radius + 0.4 * res
        return mask

    def _heading_grids(self, base: np.ndarray, scale: float = 1.0):
        """Configuration space per yaw bin: base ⊕ footprint."""
        margin = int(math.ceil((self.body.offset * scale + self.body.radius * scale) / self.map.res)) + 1
        grids = []
        for k in range(HEADINGS):
            kernel = self._mask[k] if scale == 1.0 else self._footprint_kernel(k)
            grid = binary_dilation(base, structure=kernel) | self._bar_heads[k]
            grid[:margin, :] = True
            grid[-margin:, :] = True
            grid[:, :margin] = True
            grid[:, -margin:] = True
            grids.append(grid)
        return grids

    def _footprint_free(self, i, j, k, grid) -> bool:
        i0, i1, j0, j1 = self._span[k]
        if i + i0 < 0 or i + i1 >= self.nx or j + j0 < 0 or j + j1 >= self.ny:
            return False
        self.stats["footprint_queries"] += 1
        return not grid[i + self._di[k], j + self._dj[k]].any()

    def _clear_disk(self, grid, cell, radius: int):
        ci, cj = cell
        i0, i1 = max(0, ci - radius), min(self.nx - 1, ci + radius)
        j0, j1 = max(0, cj - radius), min(self.ny - 1, cj + radius)
        ii, jj = np.mgrid[i0:i1 + 1, j0:j1 + 1]
        grid[i0:i1 + 1, j0:j1 + 1] &= (ii - ci) ** 2 + (jj - cj) ** 2 > radius * radius

    def _nearest_free(self, cell, grid, cargo=None):
        ci, cj = cell
        blocked = grid if cargo is None else (grid | cargo)
        if not blocked[ci, cj]:
            return cell
        for radius in range(1, 24):
            for di in range(-radius, radius + 1):
                for dj in (-radius, radius):
                    for i, j in ((ci + di, cj + dj), (ci + dj, cj + di)):
                        if 0 <= i < self.nx and 0 <= j < self.ny and not blocked[i, j]:
                            return i, j
        return cell

    def _disk_mask(self, grid, x, y, radius):
        ci, cj = self.map.to_cell(x, y)
        r = max(1, int(math.ceil(radius / self.map.res)))
        i0, i1 = max(0, ci - r), min(self.nx - 1, ci + r)
        j0, j1 = max(0, cj - r), min(self.ny - 1, cj + r)
        ii, jj = np.mgrid[i0:i1 + 1, j0:j1 + 1]
        mask = (ii - ci) ** 2 + (jj - cj) ** 2 <= r * r
        grid[i0:i1 + 1, j0:j1 + 1] |= mask

    def _inflate(self, grid, iterations: int):
        if iterations <= 0:
            return grid
        try:
            return binary_dilation(grid, structure=np.ones((3, 3), dtype=bool),
                                   iterations=int(iterations))
        except Exception:                        # pragma: no cover
            out = grid.copy()
            for _ in range(iterations):
                src = out.copy()
                out[1:, :] |= src[:-1, :]
                out[:-1, :] |= src[1:, :]
                out[:, 1:] |= src[:, :-1]
                out[:, :-1] |= src[:, 1:]
                out[1:, 1:] |= src[:-1, :-1]
                out[:-1, :-1] |= src[1:, 1:]
                out[1:, :-1] |= src[:-1, 1:]
                out[:-1, 1:] |= src[1:, :-1]
            return out

    def _bar_heading_grids(self):
        xs = self.map.x0 + self.map.res*np.arange(self.nx)[:,None]
        ys = self.map.y0 + self.map.res*np.arange(self.ny)[None,:]
        grids=[]
        for k in range(HEADINGS):
            yaw=k*2.*math.pi/HEADINGS
            blocked=np.zeros((self.nx,self.ny),dtype=bool)
            for sign in (-1,1):
                cx=xs+sign*self.body.offset*math.cos(yaw)
                cy=ys+sign*self.body.offset*math.sin(yaw)
                for lo,hi in self.map.bar_aabbs:
                    dx=np.maximum(np.maximum(lo[0]-cx, cx-hi[0]),0.)
                    dy=np.maximum(np.maximum(lo[1]-cy, cy-hi[1]),0.)
                    blocked |= dx*dx+dy*dy <= self.body.radius**2
            grids.append(blocked)
        return grids

    def bar_free_pose(self,x,y,yaw):
        """Exact original full-disc footprint against original physical bar AABBs."""
        for sign in (-1,1):
            cx=x+sign*self.body.offset*math.cos(yaw)
            cy=y+sign*self.body.offset*math.sin(yaw)
            for lo,hi in self.map.bar_aabbs:
                dx=max(lo[0]-cx,0.,cx-hi[0]);dy=max(lo[1]-cy,0.,cy-hi[1])
                if dx*dx+dy*dy <= self.body.radius**2:
                    return False
        return True

    @staticmethod
    def _segment_box_distance2(a,b,lo,hi):
        # Segment-AABB slab intersection, then endpoint/edge-vertex distances.
        dx,dy=b[0]-a[0],b[1]-a[1]
        t0,t1=0.,1.
        for pos,delta,low,high in ((a[0],dx,lo[0],hi[0]),(a[1],dy,lo[1],hi[1])):
            if abs(delta)<1e-12:
                if pos<low or pos>high:
                    t0,t1=1.,0.;break
            else:
                near,far=sorted(((low-pos)/delta,(high-pos)/delta))
                t0=max(t0,near);t1=min(t1,far)
        if t0 <= t1:
            return 0.
        distance=min(sum(max(lo[i]-point[i],0.,point[i]-hi[i])**2 for i in (0,1))
                     for point in (a,b))
        denom=dx*dx+dy*dy
        for x in (lo[0],hi[0]):
            for y in (lo[1],hi[1]):
                t=0. if denom<1e-16 else max(0.,min(1.,((x-a[0])*dx+(y-a[1])*dy)/denom))
                distance=min(distance,(x-a[0]-t*dx)**2+(y-a[1]-t*dy)**2)
        return distance

    def _bar_segment_free(self,a,b):
        yaw=math.atan2(b[1]-a[1],b[0]-a[0])
        r=self.body.radius
        for sign in (-1,1):
            ox=sign*self.body.offset*math.cos(yaw);oy=sign*self.body.offset*math.sin(yaw)
            first=(a[0]+ox,a[1]+oy);last=(b[0]+ox,b[1]+oy)
            for lo,hi in self.map.bar_aabbs:
                if (max(first[0],last[0])+r < lo[0] or min(first[0],last[0])-r > hi[0]
                        or max(first[1],last[1])+r < lo[1] or min(first[1],last[1])-r > hi[1]):
                    continue
                if self._segment_box_distance2(first,last,lo,hi) <= r*r:
                    return False
        return True

    def free_pose(self, x, y, yaw, grid=None, cargo=None) -> bool:
        """Whole-body check at a continuous pose (yaw-aware footprint)."""
        if not self.bar_free_pose(x,y,yaw):
            return False
        grid = self.map.nonbar_body if grid is None else grid
        c, s = math.cos(yaw), math.sin(yaw)
        px = x + self._local[:, 0] * c - self._local[:, 1] * s
        py = y + self._local[:, 0] * s + self._local[:, 1] * c
        ii = np.round((px - self.map.x0) / self.map.res).astype(np.int32)
        jj = np.round((py - self.map.y0) / self.map.res).astype(np.int32)
        if (ii < 0).any() or (jj < 0).any() or (ii >= self.nx).any() or (jj >= self.ny).any():
            return False
        if grid[ii, jj].any():
            return False
        if cargo is not None:
            ci, cj = self.map.to_cell(x, y)
            if cargo[ci, cj]:
                return False
        self.stats["local_checks"] += 1
        return True

    def _segment_free(self, a, b, grid, cargo=None, step: float | None = None) -> bool:
        if not self._bar_segment_free(a,b):
            return False
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        if dist < 1e-6:
            return self.free_pose(a[0], a[1], 0.0, grid, cargo)
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        step = step or self.map.res * 0.8
        n = max(2, int(math.ceil(dist / step)))
        for k in range(n + 1):
            t = k / n
            if not self.free_pose(a[0] + (b[0] - a[0]) * t,
                                  a[1] + (b[1] - a[1]) * t, yaw, grid, cargo):
                return False
        return True

    def smooth(self, points, grid, cargo=None, max_skip: int = 14):
        if len(points) <= 2:
            return points
        out = [points[0]]
        i = 0
        while i < len(points) - 1:
            j = min(len(points) - 1, i + max_skip)
            while j > i + 1 and not self._segment_free(points[i], points[j], grid, cargo):
                j -= 1
            out.append(points[j])
            i = j
        return out

    @staticmethod
    def _densify(points, step: float = 0.25):
        if len(points) < 2:
            return list(points)
        out = [tuple(points[0])]
        for a, b in zip(points, points[1:]):
            dist = math.hypot(b[0] - a[0], b[1] - a[1])
            n = max(1, int(math.ceil(dist / step)))
            for k in range(1, n + 1):
                t = k / n
                out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
        return out

    # ------------------------------------------------------------------- plan
    def plan(self, start, goal, cargo_obstacles=(), clear_start=True, clear_goal=True,
             extra_clearance: int = 0, start_yaw: float | None = None) -> PathPlan:
        """Global route with a yaw-aware twin-cylinder footprint.

        ``start`` / ``goal`` may be ``(x, y)`` or ``(x, y, yaw)``.  Cargo
        entries are ``(x, y, radius)`` where the radius already contains the
        mission's body stand-off, so they are used as centre-forbidden discs
        (exactly like the previous navigator) while the static field is
        checked with the real footprint.
        """
        import time

        t_start = time.perf_counter()
        self.stats["plans"] += 1
        # Bars use exact unchanged-footprint checks and receive no retry dilation.
        base = self._inflate(self.map.nonbar_body.copy(), int(extra_clearance))
        cargo = np.zeros_like(base)
        for (x, y, radius) in cargo_obstacles:
            self._disk_mask(cargo, x, y, radius)
        yaw = float(start_yaw) if start_yaw is not None else (
            float(start[2]) if len(start) > 2 else math.atan2(goal[1]-start[1],goal[0]-start[0]))
        if not self.bar_free_pose(float(start[0]),float(start[1]),yaw):
            return self._fail_plan(start,goal,"起点与真实拦车杆重叠")
        s = self.map.to_cell(float(start[0]), float(start[1]))
        g = self.map.to_cell(float(goal[0]), float(goal[1]))
        if clear_start:
            self._clear_disk(base, s, 2)
            self._clear_disk(cargo, s, 2)
        if clear_goal:
            self._clear_disk(cargo, g, 3)
        s = self._nearest_free(s, base, cargo)
        g = self._nearest_free(g, base, cargo)
        heads = self._heading_grids(base)
        yaw = float(start_yaw) if start_yaw is not None else (
            float(start[2]) if len(start) > 2 else math.atan2(goal[1] - start[1], goal[0] - start[0]))
        k_start = self._best_bin(s, yaw, heads, cargo)
        if k_start is None:
            return self._fail_plan(start, goal, "起点足迹被阻挡")
        cells = self._a_star(s, g, k_start, heads, cargo)
        if cells is None:
            # Boundary fallback: retry with a coarser footprint before giving up.
            coarse = self._heading_grids(base, scale=0.82)
            cells = self._a_star(s, g, k_start, coarse, cargo)
            if cells is None:
                self.stats["failures"] += 1
                return self._fail_plan(start, goal, "A* 无可行路径")
        pts = [self.map.to_world(i, j) for i, j, _ in cells]
        pts[0] = (float(start[0]), float(start[1]))
        pts[-1] = (float(goal[0]), float(goal[1]))
        pts = self.smooth(pts, base, cargo)
        pts = self._densify(pts, 0.25)
        if any(not self._bar_segment_free(a,b) for a,b in zip(pts,pts[1:])):
            return self._fail_plan(start,goal,"路径与真实拦车杆足迹冲突")
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
        self.stats["last_ms"] = round((time.perf_counter() - t_start) * 1000.0, 1)
        return PathPlan(pts, length, True)

    def _fail_plan(self, start, goal, reason: str) -> PathPlan:
        self.stats["last_ms"] = 0.0
        self.last_failure = reason
        return PathPlan([(float(start[0]), float(start[1])),
                         (float(goal[0]), float(goal[1]))],
                        math.hypot(goal[0] - start[0], goal[1] - start[1]), False)

    def _best_bin(self, s, yaw, heads, cargo):
        order = sorted(range(HEADINGS), key=lambda k: abs(((k * 2.0 * math.pi / HEADINGS - yaw
                                                           + math.pi) % (2.0 * math.pi)) - math.pi))
        for k in order:
            if not heads[k][s[0], s[1]] and not cargo[s[0], s[1]]:
                return k
        return None

    def _a_star(self, s, g, k_start, heads, cargo):
        return self._a_star_core(s, g, k_start, heads, cargo)

    def _a_star_core(self, s, g, k_start, heads, cargo):
        nx, ny, HB = self.nx, self.ny, HEADINGS

        def h(i, j):
            return math.hypot(i - g[0], j - g[1])

        start = (s[0], s[1], k_start)
        heap = []
        heapq.heappush(heap, (h(*s), 0.0, start))
        came = {start: None}
        cost = {start: 0.0}
        dirs = ((1, 0), (-1, 0), (0, 1), (0, -1),
                (1, 1), (1, -1), (-1, 1), (-1, -1))
        expanded = 0
        while heap:
            f, c_cur, cur = heapq.heappop(heap)
            if c_cur > cost.get(cur, 1e18):
                continue
            i, j, k = cur
            if (i, j) == g:
                self.stats["expanded"] += expanded
                self.stats["last_expanded"] = expanded
                return self._reconstruct(came, cur)
            expanded += 1
            if expanded > MAX_EXPANSIONS:
                break
            for di, dj in dirs:
                ni, nj = i + di, j + dj
                if not (0 <= ni < nx and 0 <= nj < ny):
                    continue
                if not self._bar_segment_free(self.map.to_world(i,j),self.map.to_world(ni,nj)):
                    continue
                step = self.map.res * (1.4142 if di and dj else 1.0)
                slope = abs(self.map.height[ni, nj] - self.map.height[i, j]) / step
                if slope > MAX_SLOPE:
                    continue
                if di and dj and (cargo[i + di, j] or cargo[i, j + dj]):
                    continue
                w_slope = 1.0 + Z_GRAD_WEIGHT * min(slope, 3.0)
                for dk in (-1, 0, 1):
                    nk = (k + dk) % HB
                    turn = TURN_COST * abs(dk)
                    if heads[nk][ni, nj]:
                        continue
                    if cargo[ni, nj]:
                        continue
                    key = (ni, nj, nk)
                    ncost = cost[cur] + step * w_slope + turn
                    if ncost < cost.get(key, 1e18):
                        cost[key] = ncost
                        came[key] = cur
                        heapq.heappush(heap, (ncost + h(ni, nj) * self.map.res, ncost, key))
        self.stats["expanded"] += expanded
        self.stats["last_expanded"] = expanded
        return None

    def _reconstruct(self, came, cur):
        cells = []
        while cur is not None:
            cells.append(cur)
            cur = came[cur]
        cells.reverse()
        self.stats["expanded"] += 0
        return cells

    # ------------------------------------------------------------- local map
    def local_grid(self, pose, half: float = 2.6):
        """Robot-centric sliding window of the occupied body band."""
        ci, cj = self.map.to_cell(float(pose[0]), float(pose[1]))
        r = int(math.ceil(half / self.map.res))
        i0, i1 = max(0, ci - r), min(self.nx - 1, ci + r)
        j0, j1 = max(0, cj - r), min(self.ny - 1, cj + r)
        # Exact bar checks run at every sweep sample; raster only supplies non-bars.
        return self.map.nonbar_body[i0:i1 + 1, j0:j1 + 1], (i0, j0)


class ScanPathFollower:
    """Yaw-aware local execution of a SCAN-Planner route.

    The global route comes from projected A*; every control tick a small set
    of heading offsets around the nominal look-ahead point is checked with
    the twin-cylinder footprint over a swept arc.  The cheapest collision-free
    candidate is executed, so the body dodges posts and bars without changing
    the global route.  When no candidate is free the base brakes instead of
    driving into geometry; a windowed progress monitor reports a stall so the
    mission can replan with extra clearance.
    """

    OFFSETS = (-0.70, -0.45, -0.26, -0.12, 0.0, 0.12, 0.26, 0.45, 0.70)

    def __init__(self, planner: ScanPlanner | None = None):
        self.planner = planner
        self.plan: PathPlan | None = None
        self.index = 0
        self._window_time = 0.0
        self._window_distance = 0.0
        self._window_remain = None
        self._last_position = None
        self.stuck = False
        self.blocked = False
        self.avoid = 0.0
        self._local_clock = 0.0
        self._local_grid = None
        self._local_origin = None
        self._last_target = None
        self.local_stats = {"sweeps": 0, "brakes": 0, "avoidance": 0}

    def set(self, plan: PathPlan):
        self.plan = plan
        self.index = 1 if len(plan.points) > 1 else 0
        self.reset_progress()
        self.avoid = 0.0
        self._local_grid = None
        self._last_target = None

    def reset_progress(self):
        self._window_time = 0.0
        self._window_distance = 0.0
        self._window_remain = None
        self._last_position = None
        self.stuck = False
        self.blocked = False

    def clear(self):
        self.plan = None
        self.index = 0
        self._last_target = None

    # ------------------------------------------------------ local candidate
    def _dist_to_route(self, target) -> float:
        if self.plan is None:
            return 0.0
        pts = np.asarray(self.plan.points, dtype=np.float64)
        return float(np.min(np.hypot(pts[:, 0] - target[0], pts[:, 1] - target[1])))

    def _sweep_free(self, pose, target) -> bool:
        """Twin-cylinder sweep along the arc pose -> target in the sliding map."""
        if self.planner is None:
            return True
        x, y, yaw = pose
        dx, dy = target[0] - x, target[1] - y
        dist = math.hypot(dx, dy)
        if dist < 0.12:
            return self.planner.free_pose(x, y, yaw)
        heading = math.atan2(dy, dx)
        dtheta = (heading - yaw + math.pi) % (2.0 * math.pi) - math.pi
        n = max(3, int(math.ceil(dist / 0.14)))
        grid = self._local_grid
        origin = self._local_origin
        for k in range(n + 1):
            t = k / n
            px = x + dx * t
            py = y + dy * t
            pyaw = yaw + dtheta * t
            if not self.planner.bar_free_pose(px,py,pyaw):
                return False
            if grid is not None and origin is not None:
                # Boundary fallback: outside the robot-centric window the map
                # carries no information, so only in-window cells veto a move.
                ci, cj = self.planner.map.to_cell(px, py)
                li, lj = ci - origin[0], cj - origin[1]
                if 0 <= li < grid.shape[0] and 0 <= lj < grid.shape[1]:
                    c, s = math.cos(pyaw), math.sin(pyaw)
                    fx = px + self.planner._local[:, 0] * c - self.planner._local[:, 1] * s
                    fy = py + self.planner._local[:, 0] * s + self.planner._local[:, 1] * c
                    ii = np.round((fx - self.planner.map.x0) / self.planner.map.res).astype(np.int32)
                    jj = np.round((fy - self.planner.map.y0) / self.planner.map.res).astype(np.int32)
                    li = ii - origin[0]
                    lj = jj - origin[1]
                    inside = (li >= 0) & (li < grid.shape[0]) & (lj >= 0) & (lj < grid.shape[1])
                    if np.any(grid[li[inside], lj[inside]]):
                        return False
            else:
                if not self.planner.free_pose(px, py, pyaw):
                    return False
        self.local_stats["sweeps"] += 1
        return True

    def _choose_target(self, pose, nominal):
        """Pick the cheapest collision-free heading offset around the nominal."""
        if self.planner is None:
            return nominal, 0.0
        best = None
        x, y, yaw = pose
        for offset in self.OFFSETS:
            c, s = math.cos(offset), math.sin(offset)
            dx, dy = nominal[0] - x, nominal[1] - y
            target = (x + c * dx - s * dy, y + s * dx + c * dy)
            if not self._sweep_free(pose, target):
                continue
            deviation = self._dist_to_route(target)
            cost = 1.4 * abs(offset) + 0.55 * deviation + 0.10 * offset * offset
            if best is None or cost < best[0]:
                best = (cost, target, offset)
        if best is None:
            return nominal, None
        return best[1], best[2]

    # -------------------------------------------------------------- command
    def command(self, pose, lookahead=0.75, speed=0.62, fine_distance=0.55, dt=0.02):
        if self.plan is None or not self.plan.points:
            return np.zeros(3, dtype=np.float32), None, 0.0
        pts = self.plan.points
        x, y, yaw = pose
        while self.index < len(pts) - 1 and math.hypot(
                pts[self.index][0] - x, pts[self.index][1] - y) < 0.30:
            self.index += 1
        target = pts[-1]
        acc = 0.0
        prev = (x, y)
        for k in range(self.index, len(pts)):
            seg = math.hypot(pts[k][0] - prev[0], pts[k][1] - prev[1])
            if acc + seg >= lookahead or k == len(pts) - 1:
                target = pts[k]
                break
            acc += seg
            prev = pts[k]
        # Robot-centric sliding map refresh (10 Hz is enough for a 2.6 m window).
        self._local_clock += dt
        if self._local_grid is None or self._local_clock >= 0.1:
            self._local_clock = 0.0
            self._local_grid, self._local_origin = self.planner.local_grid(pose) \
                if self.planner is not None else (None, None)
        chosen, offset = self._choose_target(pose, target)
        if offset is None:
            self.blocked = True
            self.local_stats["brakes"] += 1
            if self.planner is not None:
                self.planner.stats["local_blocked"] += 1
            self._advance_stall(pose, dt, 0.0)
            return np.zeros(3, dtype=np.float32), target, math.hypot(pts[-1][0] - x, pts[-1][1] - y)
        self.blocked = False
        if offset != 0.0:
            self.local_stats["avoidance"] += 1
        self.avoid = offset
        target = chosen
        # Cross-track correction along the route (same gain as the old follower).
        nearest = min(range(len(pts)), key=lambda k: (pts[k][0] - x) ** 2 + (pts[k][1] - y) ** 2)
        k0 = max(0, nearest - 1)
        k1 = min(len(pts) - 1, nearest + 1)
        ax, ay = pts[k0]
        bx, by = pts[k1]
        vx, vy = bx - ax, by - ay
        ex, ey = x - pts[nearest][0], y - pts[nearest][1]
        lat_body = -math.sin(yaw) * ex + math.cos(yaw) * ey
        dx, dy = target[0] - x, target[1] - y
        err = (math.atan2(dy, dx) - yaw + math.pi) % (2 * math.pi) - math.pi
        remain = math.hypot(pts[-1][0] - x, pts[-1][1] - y)
        v = speed
        if remain < fine_distance:
            v = max(0.16, speed * remain / max(0.05, fine_distance))
        v *= max(0.12, 1.0 - abs(err) / 1.35)
        v *= 1.0 - 0.45 * min(abs(offset), 0.7)
        if abs(err) > 1.15:
            v = 0.08
        wz = float(np.clip(1.9 * err, -1.18, 1.18))
        vy_cmd = float(np.clip(-0.75 * lat_body, -0.30, 0.30)) * (1.0 if remain > 0.5 else 0.0)
        self._advance_stall(pose, dt, remain)
        return np.array([v, vy_cmd, wz], dtype=np.float32), target, remain

    def _advance_stall(self, pose, dt, remain):
        position = np.array([pose[0], pose[1]], dtype=np.float64)
        if self._last_position is not None:
            self._window_distance += float(np.linalg.norm(position - self._last_position))
        self._last_position = position
        if remain > max(0.65, 0.55) and not self.blocked:
            if self._window_remain is None:
                self._window_remain = remain
            self._window_time += dt
            if self._window_time >= 1.6:
                progress = self._window_remain - remain
                self.stuck = self._window_distance < 0.12 and progress < 0.10
                self._window_time = 0.0
                self._window_distance = 0.0
                self._window_remain = remain
        elif self.blocked:
            # A blocked horizon is itself a stall signal, but give the local
            # planner two seconds of braking before the mission replans.
            self._window_time += dt
            if self._window_time >= 2.0:
                self.stuck = True
                self._window_time = 0.0
                self._window_distance = 0.0
                self._window_remain = remain
        else:
            self.reset_progress()
            self._last_position = position

    @property
    def done(self) -> bool:
        return self.plan is None
