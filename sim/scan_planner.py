"""Thin constructor/API facade for compiled C++ scan_planner control."""
from ._native import control as _native

class PathPlan(_native.PathPlan):
    def __init__(self, *args, **kwargs):
        super().__init__()
        self._initialize(*args, **kwargs)

class TwinCylinder(_native.TwinCylinder):
    def __init__(self, *args, **kwargs):
        super().__init__()
        self._initialize(*args, **kwargs)

class SpatialMap(_native.SpatialMap):
    def __init__(self, *args, **kwargs):
        super().__init__()
        self._initialize(*args, **kwargs)

class ScanPlanner(_native.ScanPlanner):
    def __init__(self, *args, **kwargs):
        super().__init__()
        self._initialize(*args, **kwargs)

class ScanPathFollower(_native.ScanPathFollower):
    def __init__(self, *args, **kwargs):
        super().__init__()
        self._initialize(*args, **kwargs)

_geom_aabb = _native._geom_aabb
_bar_aabb = _native._bar_aabb
WALKABLE_PREFIXES = _native.scan_planner_WALKABLE_PREFIXES
BLOCKING_PREFIXES = _native.scan_planner_BLOCKING_PREFIXES
BODY_BAND = _native.scan_planner_BODY_BAND
HEADINGS = _native.scan_planner_HEADINGS
TURN_COST = _native.scan_planner_TURN_COST
Z_GRAD_WEIGHT = _native.scan_planner_Z_GRAD_WEIGHT
MAX_SLOPE = _native.scan_planner_MAX_SLOPE
MAX_EXPANSIONS = _native.scan_planner_MAX_EXPANSIONS
