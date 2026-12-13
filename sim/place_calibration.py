"""Sensor-only ground-marker selection and explicit local XY placement frame."""
from dataclasses import dataclass
import math
import numpy as np
from .config import (ARM_PICK_BASE_HEIGHT, ARM_PLACE_SIDE_OFFSET,
    ZONE_OBSERVE_STAND_OFFSET, PLACE_PATCH_MAX_ERROR, PLACE_PATCH_MIN_COVERAGE)
from .zone_patch_detector import detect_patches


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


@dataclass(frozen=True)
class PlacePatch:
    category: str
    body_xyz: np.ndarray
    coverage: float
    confidence: float
    frame_id: int
    stamp: float
    context: tuple
    capture_pose: np.ndarray | None = None

    def error_body(self, side):
        return self.body_xyz[:2] - [ZONE_OBSERVE_STAND_OFFSET, side * ARM_PLACE_SIDE_OFFSET]


def detect_place_patch(rgb, depth, category, side, *, frame_id=-1, stamp=-1., context=(), estimated_pose=None):
    if rgb is None or depth is None:
        return None
    rgb, depth = np.asarray(rgb), np.asarray(depth, dtype=float)
    if (rgb.ndim != 3 or rgb.shape[2] != 3 or depth.ndim != 2
            or rgb.shape[:2] != depth.shape
            or np.count_nonzero(np.isfinite(depth) & (depth > .05)) < 200):
        return None
    candidates = []
    expected = np.array([ZONE_OBSERVE_STAND_OFFSET, side * ARM_PLACE_SIDE_OFFSET])
    for det in detect_patches(rgb, depth, best_per_color=False,
                             ground_z=(-ARM_PICK_BASE_HEIGHT-.06, -ARM_PICK_BASE_HEIGHT+.06)):
        body = np.asarray(det.body_xyz, dtype=float)
        if (det.category != category or det.clipped
                or not np.isfinite(det.coverage) or not PLACE_PATCH_MIN_COVERAGE <= det.coverage <= 1.
                or not np.isfinite(det.confidence) or not 0. <= det.confidence <= 1.
                or body.shape != (3,) or not np.isfinite(body).all()
                or np.any(abs(body[:2]-expected) > PLACE_PATCH_MAX_ERROR)
                or abs(body[2]+ARM_PICK_BASE_HEIGHT) > .06):
            continue
        candidates.append(det)
    # All eligible components participate: two plausible identities are ambiguous.
    if len(candidates) != 1:
        return None
    det = candidates[0]
    return PlacePatch(category, np.asarray(det.body_xyz, dtype=float).copy(),
                      float(det.coverage), float(det.confidence), int(frame_id), float(stamp), tuple(context),
                      None if estimated_pose is None else np.asarray(estimated_pose,dtype=float).copy())


@dataclass(frozen=True)
class PlacementAnchor:
    """Freeze one XY correction; propagate only selected-estimator deltas/yaw."""
    anchor_xy: np.ndarray
    navigation_pose: np.ndarray
    context: tuple
    frame_id: int
    stamp: float

    @classmethod
    def from_patch(cls, home, navigation_pose, patch):
        pose = np.asarray(navigation_pose, dtype=float)
        return cls(np.asarray(home, dtype=float)-rotation(pose[2])@patch.body_xyz[:2],
                   pose.copy(), patch.context, patch.frame_id, patch.stamp)

    @property
    def identity(self):
        return (self.context, self.frame_id, self.stamp)

    def pose(self, navigation_pose, context):
        pose = np.asarray(navigation_pose, dtype=float)
        if pose.shape != (3,) or not np.isfinite(pose).all() or tuple(context) != self.context:
            return None
        return np.array([*(self.anchor_xy+pose[:2]-self.navigation_pose[:2]), pose[2]])


def placement_body_center(center, estimated_pose, base_height=ARM_PICK_BASE_HEIGHT):
    center, pose = np.asarray(center, dtype=float), np.asarray(estimated_pose, dtype=float)
    if center.shape != (3,) or pose.shape != (3,) or not np.isfinite(center).all() or not np.isfinite(pose).all():
        raise ValueError('finite placement center and estimated pose required')
    return np.array([*(rotation(pose[2]).T@(center[:2]-pose[:2])), center[2]-base_height])
