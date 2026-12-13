"""XY alignment from a known box and measured relative center.

The raw estimator owns yaw and motion. No simulator object or pose is read here.
"""
from dataclasses import dataclass,field
import math
import numpy as np
from .config import VISION_MAX_AGE, ARM_PICK_BASE_HEIGHT


def rotation(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])


def map_to_body(point,pose,height):
    return rotation(float(pose[2])).T@(np.asarray(point)-[pose[0],pose[1],height])


def qualified_measurement_source(m,allow_depth_geometry=False):
    if m.source=='yolo_obb':
        return m.confidence>=.50 and m.category in ('food','tool','instrument','medicine') and m.category_source=='model'
    return (allow_depth_geometry and m.source=='depth_geometry' and m.geometry_supported
            and m.category=='debug_depth' and m.category_source=='bypassed' and m.confidence==0.)


@dataclass(frozen=True)
class LandmarkMeasurement:
    target: int
    landmark: np.ndarray
    relative: np.ndarray
    category: str
    confidence: float
    frame_id: int
    stamp: float
    raw_pose: np.ndarray
    raw_stamp: float
    context: tuple
    residual: float
    source: str=field(default='yolo_obb',kw_only=True)
    category_source: str=field(default='model',kw_only=True)
    geometry_supported: bool=field(default=False,kw_only=True)
    landmark_source: str=field(default='known_layout',kw_only=True)

    def translation(self):
        base_xy=self.landmark[:2]-rotation(float(self.raw_pose[2]))[:2,:2]@self.relative[:2]
        return np.array([*(base_xy-self.raw_pose[:2]),0.])


class LandmarkAlignment:
    def __init__(self,allow_depth_geometry=False):
        self.allow_depth_geometry=allow_depth_geometry
        self.context=None
        self.revision=0
        self.clear()

    def clear(self,context=None):
        self.context=context
        self.offset=np.zeros(3)
        self.valid=False
        self.large_pending=False
        self.pending=None
        self.accepted=None
        self.last_stamp=-1.
        self.last_frame=-1
        self.revision+=1
        self.reason='unanchored'
        self.navigation_anchor_identity=None

    def reset_authorization(self,raw_pose,raw_stamp,now,context):
        """Start new box proof without discarding a fresh navigation frame."""
        if (not self.valid or not np.isfinite(self.offset).all()
                or self.corrected(raw_pose,raw_stamp,now,context)[0] is None):
            self.clear(context)
            return
        self.accepted=None;self.pending=None;self.large_pending=False
        self.last_stamp=-1.;self.last_frame=-1
        self.revision+=1

    def corrected(self,raw_pose,raw_stamp,now,context):
        if (raw_pose is None or np.asarray(raw_pose).shape!=(3,)
                or not np.isfinite(raw_pose).all() or not 0<=now-raw_stamp<=VISION_MAX_AGE
                or context!=self.context or context[0] in ('invalid','relocalizing')):
            return None,ARM_PICK_BASE_HEIGHT
        pose=np.asarray(raw_pose,dtype=float).copy()
        if self.valid:pose[:2]+=self.offset[:2]
        return pose,ARM_PICK_BASE_HEIGHT

    def adopt_navigation_xy(self,raw_pose,raw_stamp,now,context,anchored_pose,identity):
        """Promote measured placement XY to navigation, without box-pick authority."""
        if self.corrected(raw_pose,raw_stamp,now,context)[0] is None:
            return False
        pose=np.asarray(anchored_pose,dtype=float)
        raw=np.asarray(raw_pose,dtype=float)
        if (pose.shape!=(3,) or not np.isfinite(pose).all()
                or abs((pose[2]-raw[2]+math.pi)%(2*math.pi)-math.pi)>1e-6):
            return False
        self.offset=np.array([*(pose[:2]-raw[:2]),0.])
        self.valid=True;self.large_pending=False
        self.accepted=None;self.pending=None
        self.last_stamp=-1.;self.last_frame=-1
        self.revision+=1
        self.reason='place_patch_rgbd'
        self.navigation_anchor_identity=identity
        return True

    def qualified(self,m,now):
        if (m.context!=self.context or not qualified_measurement_source(m,self.allow_depth_geometry)
                or not 0<=now-m.stamp<=VISION_MAX_AGE
                or not 0<=m.stamp-m.raw_stamp<=VISION_MAX_AGE
                or not 0<=m.residual<=.60 or m.frame_id<0
                or np.asarray(m.raw_pose).shape!=(3,)
                or np.asarray(m.landmark).shape!=(3,) or np.asarray(m.relative).shape!=(3,)
                or not np.isfinite(m.raw_pose).all()):
            return False
        return bool(np.isfinite(m.landmark).all() and np.isfinite(m.relative).all()
                    and np.isfinite(m.translation()).all())

    def offer(self,measurement,now,locked=False,allow_commit=True):
        if not allow_commit:
            return False
        m=measurement
        if (not self.qualified(m,now)
                or m.stamp<=self.last_stamp or m.frame_id<=self.last_frame):
            self.reason='invalid_measurement';return False
        offset=m.translation()
        self.last_stamp=m.stamp;self.last_frame=m.frame_id
        if locked:
            self.reason='action_frame_locked';return False
        large=self.valid and np.linalg.norm(offset[:2]-self.offset[:2])>.10
        if large:self.large_pending=True
        previous=self.pending;self.pending=m
        if (previous is None or not self.qualified(previous,now)
                or (previous.target,previous.category,previous.context,previous.source,previous.landmark_source)
                    !=(m.target,m.category,m.context,m.source,m.landmark_source)):
            self.reason='need_second_frame';return False
        old=previous.translation()
        yaw=(m.raw_pose[2]-previous.raw_pose[2]+math.pi)%(2*math.pi)-math.pi
        if np.linalg.norm(offset[:2]-old[:2])>.030 or abs(yaw)>.020:
            self.reason='inconsistent_frames';return False
        if not allow_commit:
            self.reason='commit_stage_blocked';return False
        self.offset=(old+offset)*.5
        self.valid=True;self.large_pending=False
        self.accepted=m;self.revision+=1;self.reason='accepted'
        return True

    def authorized(self,target,now,proof=None):
        """A held anchor needs fresh calibration or a fresh consistent proof.

        Read-only proofs keep settling observable without mutating the frame.
        They obey the two-frame XY consistency limit; camera Z is not calibrated.
        """
        m=self.accepted
        if not (self.valid and not self.large_pending and m is not None
                and m.target==target and m.context==self.context):
            return False
        if proof is None:
            return bool(0<=now-m.stamp<=VISION_MAX_AGE)
        if (not self.qualified(proof,now) or proof.target!=target
                or proof.category!=m.category or proof.source!=m.source or proof.landmark_source!=m.landmark_source or proof.stamp<m.stamp
                or proof.frame_id<m.frame_id):
            return False
        change=proof.translation()-self.offset
        return bool(np.isfinite(change).all() and np.linalg.norm(change[:2])<=.030)
