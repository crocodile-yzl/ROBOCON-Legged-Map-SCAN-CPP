"""Mission API combining Python task services with native state machines.

Scoring, task data, pickup, and delivery are retained as Python services from
the original SCAN workspace. Mission scheduling, observation, return states,
and the obstacle tour are supplied by the compiled control extension.
"""
from .mission_python import DeliverTask, PickTask, RuleScoring, TaskState
from ._native import control as _native


class ObserveTask(_native.ObserveTask):
    def __init__(self, *args, **kwargs):
        super().__init__()
        self._initialize(*args, **kwargs)


class ReturnToPickupTask(_native.ReturnToPickupTask):
    def __init__(self, *args, **kwargs):
        super().__init__()
        self._initialize(*args, **kwargs)


class ReturnTask(_native.ReturnTask):
    def __init__(self, *args, **kwargs):
        super().__init__()
        self._initialize(*args, **kwargs)


class MissionController(_native.MissionController):
    def __init__(self, *args, **kwargs):
        super().__init__()
        self._initialize(*args, **kwargs)


class ObstacleTour(_native.ObstacleTour):
    def __init__(self, *args, **kwargs):
        super().__init__()
        self._initialize(*args, **kwargs)


pick_target_body = _native.pick_target_body
pick_coordinate_command = _native.pick_coordinate_command
_wrap = _native._wrap
_place_motion = _native._place_motion
_pose_dict = _native._pose_dict

MISSION_BACKEND = _native.MISSION_BACKEND
MISSION_CONTROLLER_BACKEND = _native.MISSION_CONTROLLER_BACKEND
OBSERVE_TASK_BACKEND = _native.OBSERVE_TASK_BACKEND
RETURN_TASK_BACKEND = _native.RETURN_TASK_BACKEND
RETURN_TO_PICKUP_BACKEND = _native.RETURN_TO_PICKUP_BACKEND
OBSTACLE_TOUR_BACKEND = _native.OBSTACLE_TOUR_BACKEND
