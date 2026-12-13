"""Shared constants, rule-book geometry, and the policy decision tree."""
from __future__ import annotations

import os
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
ASSETS = HERE / "assets"
SCENE = ASSETS / "scene.xml"
POLICY = ASSETS / "sdog_supermimic_flat.onnx"
WEB = HERE / "web"

HOST = "127.0.0.1"
PORT = 8731

# Rule-book cargo classes (食品 / 工具 / 仪器 / 药品).
CATEGORIES = ("food", "tool", "instrument", "medicine")
CATEGORY_ZH = {
    "food": "食品箱",
    "tool": "工具箱",
    "instrument": "仪器箱",
    "medicine": "药品箱",
}
CATEGORY_COLORS = {
    "food": "#19c46a",
    "tool": "#9aa7b6",
    "instrument": "#337df4",
    "medicine": "#e8474d",
}
CATEGORY_RGBA = {
    "food": (0.10, 0.77, 0.42, 1.0),
    "tool": (0.61, 0.66, 0.73, 1.0),
    "instrument": (0.20, 0.49, 0.96, 1.0),
    "medicine": (0.91, 0.28, 0.31, 1.0),
}

STORAGE = [
    (9.30, -1.50, "food"), (9.30, -0.50, "tool"),
    (9.30, 0.50, "instrument"), (9.30, 1.50, "medicine"),
    (10.30, -1.50, "medicine"), (10.30, -0.50, "instrument"),
    (10.30, 0.50, "tool"), (10.30, 1.50, "food"),
]
HOME = {
    "food": (12.85, -1.35),
    "tool": (12.85, -0.45),
    "instrument": (12.85, 0.45),
    "medicine": (12.85, 1.35),
}
HOME_ORDER = ("food", "tool", "instrument", "medicine")

START_LOGISTICS = (7.60, 0.00, 0.34)
START_OBSTACLE = (0.00, 0.00, 0.34)
START_MANUAL = (7.60, 0.00, 0.34)

# Free-space guidepoints used by the obstacle demonstration.  Each checkpoint
# is (x, y, label, points).
OBSTACLE_ROUTE = [
    (0.00, 0.00, "启动区 1", 0),
    (0.00, 1.10, "高墙接近", 0),
    (1.20, 1.10, "高墙", 150),
    (-2.00, 1.20, "单木桥", 150),
    (-4.40, 1.20, "砖木坑", 150),
    (-4.40, -1.20, "沟壑组合", 150),
    (-2.83, -1.20, "轮胎阵", 150),
    (1.00, -1.20, "限高框架", 150),
    (3.80, -1.20, "绕桩 · A", 110),
    (6.00, -0.40, "绕桩 · B", 110),
    (4.60, 1.20, "梅花桩", 150),
    (0.00, 0.00, "返回启动区", 0),
]
OBSTACLE_CHECKPOINT_RADIUS = 0.62

MISSION_SECONDS = 180.0
# Autonomous logistics uses only the right suction arm, one box per trip.
# This policy is fixed: legacy ROBOCON_CARRY_LIMIT cannot re-enable pairing.
MISSION_ARM_SIDE = -1
CARRY_LIMIT = 1
ROBOT_RADIUS = 0.30

# Rule book (V2.0, section 3.2): each cargo box is a 200 mm cube made of
# corrugated cardboard with a mass of **no more than 0.3 kg**.  The
# simulator uses the upper bound so contact and stack behaviour is
# conservative.  Boxes collide with the robot, the field, the walls and each
# other; they are only made non-colliding while a gripper holds them.
CARGO_MASS = 0.30
CARGO_HALF_SIZE = 0.10

# Fixed standing calibration for body-frame grasping, in meters. The .34 m
# spawn height is not the settled stance height. Camera alignment changes XY
# only; neither camera depth nor live base truth adjusts this parameter.
ARM_PICK_BASE_HEIGHT = 0.260
# Fixed ground-box center in the body frame; map/camera Z cannot change it.
ARM_PICK_BODY_CENTER_Z = CARGO_HALF_SIZE + 0.001 - ARM_PICK_BASE_HEIGHT
VISION_NOMINAL_BASE_HEIGHT = ARM_PICK_BASE_HEIGHT
VISION_MAX_AGE = 0.8
VISION_ZONE_MIN_COVERAGE = 0.85

# Shared pinhole/installation calibration. Keep this module stdlib-only so
# ROS Python 3.10 can read it without loading MuJoCo/ONNX dependencies.
# Optical center ahead of the front thigh roots (x=0.191m), pitched down.
CAMERA_OFFSET = (0.23, 0.0, 0.04)
CAMERA_PITCH = math.radians(20.0)
CAMERA_FOV_Y = math.radians(58.0)
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 360
CAMERA_FOV_X = 2 * math.atan(math.tan(CAMERA_FOV_Y / 2) * CAMERA_WIDTH / CAMERA_HEIGHT)
CAMERA_RANGE = 3.0
PERCEPTION_HZ = 5.0
ZONE_OBSERVE_STAND_OFFSET = 0.715
# Pixel-area proxy, validated at the observation station; not visible ground fraction.
PLACE_PATCH_MIN_COVERAGE = 0.45
PLACE_PATCH_MAX_ERROR = 0.14
PLACE_PATCH_ALIGN = 0.015
PLACE_PATCH_CONSISTENCY = 0.030
PLACE_PATCH_TIMEOUT = 6.0
PLACE_HEADING_TOLERANCE = 0.10
PLACE_HEADING_RATE_LIMIT = 0.55
PLACE_RETREAT_SECONDS = 0.8
DEBUG_LIFT_MIN_RISE = 0.10
DEBUG_LIFT_HOLD = 0.50
DEBUG_LIFT_MAX_SLIP = 0.004
BOX_OBSERVE_STAND_OFFSET = 0.65

# Two joint-driven arms with suction cups.  Every joint is a single-axis
# hinge with a position actuator; the root of each arm is rigidly attached to
# base_link.  Coordinates are in the base_link frame (+x forward, +y left,
# +z up).  A 4-DoF chain (yaw + 3 pitches) lets the cup reach a 3-D point while
# keeping the suction face vertical.
# 紧凑型机械臂：上臂+前臂 0.49 m、吸杆 0.10 m。旧版 0.62 m 连杆 +
# 0.18 m 吸杆在机身侧面形成过长的悬臂，收臂时吸盘会扫到已叠放的箱体。
ARM_LINK_UPPER = 0.25
ARM_LINK_FORE = 0.24
ARM_SHOULDER = (0.05, 0.12, 0.10)       # x, |y| (mirrored per side), z
ARM_CUP_OFFSET = 0.10                   # wrist frame origin -> suction face
ARM_CUP_RADIUS = 0.036                  # outer suction-rim radius
ARM_GRASP_MARGIN = 0.006                # cup rim must stay this far inside the box top
# 收臂姿态把吸盘抬到机身坐标系 z≈0.30 m（世界高度≈0.55 m），高于第二层
# 箱顶 0.40 m，避免换臂投放时蹭到刚叠好的箱子。
ARM_READY_JOINTS = (0.00, -1.50, 1.30)  # yaw, shoulder, elbow (wrist = -(sum))
ARM_READY_YAW = 0.45                     # 收臂时向外张开的角度 (rad)
ARM_JOINT_RATE = 4.0                     # rad/s target slew
ARM_CARRY_BOX = (0.24, 0.30, 0.24)       # body-frame box centre while carried
ARM_PICK_STAND_OFFSET = 0.48             # front camera sees both arm workspaces
ARM_PICK_SIDE_OFFSET = 0.18
# .715m observation -> .465m placement uses the original .25m memory bound.
ARM_PLACE_STAND_OFFSET = 0.465
ARM_PLACE_SIDE_OFFSET = 0.18
ARM_PLACE_FORWARD_BACKOFF = 0.030  # Pull only the frozen placement target toward the body.
# 吸盘必须真正贴到箱顶再吸附；3 cm 的旧容差会让箱子悬空 2 cm，释放时掉落。
# 落箱后的竖直抬升必须留在紧凑臂可达范围内，并在收臂完成后才允许底盘移动。
ARM_REACH_TOLERANCE = 0.006
ARM_HOVER_HEIGHT = 0.12
ARM_RETRACT_LIFT = 0.12            # 落箱后先竖直抬起；叠放时也在紧凑臂可达范围内

# Policy command envelope (m/s, m/s, rad/s).
CMD_LIMITS = (1.15, 0.55, 1.20)
CRUISE_SPEED = 0.62
FINE_SPEED = 0.34

# Mid-360-shaped simulation sensor budgets. The simulator uses MuJoCo ray
# casts, so the ray budget is higher than the returned point count because
# rays can miss the field geometry. The default keeps ordinary development
# machines close to real time; high-fidelity input remains available for
# sensor-load tests.
LIDAR3D_CHANNELS = 16
LIDAR3D_SCAN_HZ = 10.0
LIDAR3D_PROFILE = os.environ.get("ROBOCON_LIDAR_PROFILE", "realtime").strip().lower()
LIDAR3D_RAY_BUDGETS = {
    # 每条扫描的射线数；默认档要在本机维持 50 Hz 控制步（≈1.0 仿真秒/秒）。
    "realtime": 4_000,
    "balanced": 8_000,
    "high_fidelity": 70_400,
}
if LIDAR3D_PROFILE not in LIDAR3D_RAY_BUDGETS:
    raise ValueError(
        f"Unknown ROBOCON_LIDAR_PROFILE={LIDAR3D_PROFILE!r}; "
        f"choose one of {', '.join(LIDAR3D_RAY_BUDGETS)}"
    )
LIDAR3D_RAYS_PER_SCAN = int(
    os.environ.get("ROBOCON_LIDAR_RAYS_PER_SCAN", LIDAR3D_RAY_BUDGETS[LIDAR3D_PROFILE])
)
LIDAR3D_MAX_RANGE = 9.0
LIDAR3D_NOISE_STD = 0.004
LIDAR3D_AZIMUTH_GOLDEN_RATIO = 0.6180339887498949

# Camera presets: azimuth / elevation / distance.
CAMERA_PRESETS = {
    "chase": {"azimuth": 180.0, "elevation": -18.0, "distance": 3.9},
    "top": {"azimuth": 180.0, "elevation": -89.5, "distance": 13.5},
    "wide": {"azimuth": 145.0, "elevation": -32.0, "distance": 9.0},
}

# Static decision tree shown in the dashboard.  ``path`` from the live
# controller is a list of these ids.
TREE = {
    "id": "root", "label": "右臂逐列搬运", "hint": "右列由下到上，再向左逐列；抓一个送一个",
    "children": [
        {"id": "guard", "label": "安全 / 时间守卫", "children": [
            {"id": "recover", "label": "恢复姿态", "leaf": True},
            {"id": "return", "label": "返回启动区", "leaf": True},
            {"id": "blocked", "label": "序列失败 · 等待重置", "leaf": True},
        ]},
        {"id": "full", "label": "右臂持有 1 箱？", "children": [
            {"id": "deliver", "label": "立即送至识别类别归位区", "leaf": True},
            {"id": "wait", "label": "持箱类别未知 · 原地等待", "leaf": True},
        ]},
        {"id": "empty", "label": "仅处理当前顺序箱", "children": [
            {"id": "observe", "label": "只观察当前箱", "leaf": True},
            {"id": "pick_new", "label": "右臂抓取当前箱", "leaf": True},
            {"id": "done", "label": "序列完成 · 返回", "leaf": True},
        ]},
    ],
}

# Rules scoring.
SCORE_STORAGE = 100
SCORE_HOME_FULL = 100
SCORE_HOME_PARTIAL = 50
SCORE_STACK = 150
SCORE_BAR = 100
PENALTY_WRONG_ZONE = 20
