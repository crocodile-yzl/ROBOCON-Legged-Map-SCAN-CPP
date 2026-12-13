"""C++ locomotion, ONNX inference, observation and PD compatibility exports."""
from ._native import control as _control
JOINT_NAMES = list(_control.JOINT_NAMES)
for _name in ("STAND", "JOINT_ACTION_SCALE", "KP", "KD", "EFFORT_LIMIT", "FULL_TORQUE_SPEED", "MAX_JOINT_SPEED", "CONTROL_DT", "SIM_DT", "DECIMATION", "HISTORY_LENGTH", "OBS_DIM", "GAIT_PERIOD", "GAIT_STEPS", "MOVING_COMMAND_THRESHOLD", "quat_to_yaw", "quat_to_matrix", "projected_gravity", "velocity_body", "pd_control", "SdogPolicy"):
    globals()[_name] = getattr(_control, _name)
del _name
