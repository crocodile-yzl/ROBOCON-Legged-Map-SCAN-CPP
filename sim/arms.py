"""Thin constructor/API facade for compiled C++ arms control."""
from ._native import control as _native

class ArmState(_native.ArmState):
    def __init__(self, *args, **kwargs):
        super().__init__()
        self._initialize(*args, **kwargs)

class ArmController(_native.ArmController):
    def __init__(self, *args, **kwargs):
        super().__init__()
        self._initialize(*args, **kwargs)

nearest_angle = _native.nearest_angle
quat_from_yaw = _native.quat_from_yaw
quat_rotate = _native.quat_rotate
quat_rotate_inv = _native.quat_rotate_inv
solve_arm_ik = _native.solve_arm_ik
solve_arm_body_ik = _native.solve_arm_body_ik
arm_body_fk = _native.arm_body_fk
WORLD_UP = _native.arms_WORLD_UP
_EPS = _native.arms__EPS
