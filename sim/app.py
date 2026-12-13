"""ROBOCON 2027 S-Dog obstacle / logistics simulator web application.

Run:
    python -m sim.app --port 8731
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import mimetypes
import os
import pathlib
import struct
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import mujoco
import numpy as np

from . import scene as scene_builder
from .arms import ArmController
from .cargo import CargoManager
from .config import (
    ARM_CARRY_BOX, ARM_CUP_OFFSET, ARM_LINK_FORE, ARM_LINK_UPPER, ASSETS, CAMERA_PRESETS,
    ARM_PICK_BASE_HEIGHT, ARM_PICK_BODY_CENTER_Z, ARM_HOVER_HEIGHT,
    CARGO_HALF_SIZE, CARGO_MASS, CATEGORIES, CATEGORY_COLORS, CATEGORY_ZH,
    CMD_LIMITS, HOST, HOME, HOME_ORDER, LIDAR3D_CHANNELS, LIDAR3D_MAX_RANGE,
    LIDAR3D_NOISE_STD, LIDAR3D_PROFILE, LIDAR3D_RAYS_PER_SCAN, LIDAR3D_SCAN_HZ,
    MISSION_SECONDS, OBSTACLE_CHECKPOINT_RADIUS, OBSTACLE_ROUTE, POLICY, PORT,
    SCENE, START_LOGISTICS, START_MANUAL, START_OBSTACLE, STORAGE, TREE, WEB,
    CAMERA_PITCH, CAMERA_RANGE, CARRY_LIMIT, MISSION_ARM_SIDE,
)
from .glim_bridge import GLIMBridge
from .localization import GLIMLocalizer, LidarScanner, LidarScanner3D
from .minimap import render as render_map
from .mission import MissionController, RuleScoring, PickTask, DeliverTask, ReturnToPickupTask
from .perception import (
    CAMERA_FOV_X, CAMERA_FOV_Y, CAMERA_HEIGHT, CAMERA_OFFSET, CAMERA_WIDTH,
    PERCEPTION_HZ, DepthBoxDetector, PerceptionWorld, KnownBoxesWorld, select_vision_estimate, valid_estimate,
)
from .ros_camera import CameraStreamer
from .yolo_detector import DEFAULT_MODEL, add_yolo_arguments
from .scan_planner import ScanPathFollower, ScanPlanner
from .robot import SdogPolicy, quat_to_yaw
from ._native import native as native_control

MJB = ASSETS / "scene.mjb"
MJB_GZ = ASSETS / "scene.mjb.gz"
POSE_MAGIC = 0x52424F50  # "RBOP"

MODES = {
    "logistics": {
        "label": "物资归位 · 决策树",
        "short": "任务赛",
        "description": "8 个物资箱从存放区搬运至对应归位区，最多携带 2 箱，优先同类叠放。",
        "spawn": START_LOGISTICS,
    },
    "obstacle": {
        "label": "障碍赛 · 越障航线",
        "short": "障碍赛",
        "description": "沿 8 个障碍的检查点自主行进，展示 S-Dog 策略与 GLIM 定位的越障表现。",
        "spawn": START_OBSTACLE,
    },
    "manual": {
        "label": "手动驾驶 · 自由探索",
        "short": "手动",
        "description": "W/S 前后、A/D 横移、Q/E 转向，Shift 加速，空格停车。",
        "spawn": START_MANUAL,
    },
}


class SimState:
    def __init__(self):
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.paused = False
        self.pose_lock = threading.Lock()
        self.pose_packet = b""
        self.pose_seq = 0
        self.pose_time = 0.0
        self.scene_bytes: bytes = b""
        self.scene_gzip: bytes = b""
        self.scene_version = 0
        self.reset_id = 0
        self.camera_mode = "chase"
        self.orbit_azimuth = 135.0
        self.orbit_elevation = -28.0
        self.orbit_distance = 6.0
        self.reset_requested = False
        self.layout_requested: list[tuple[float, float]] | None = None
        self.layout_confirmed = False
        self.layout_applied = threading.Event()
        self.relocalize_requested = False
        self.pending_mode: str | None = None
        self.keys: set[str] = set()
        self.telemetry: dict = {"ok": False}
        self.map_png = b""
        self.depth_jpeg = b""
        self.config: dict = {}
        self.error: str | None = None


# Obstacle task decisions are implemented by the native control backend.
from .mission import ObstacleTour


class Simulator(threading.Thread):
    def __init__(self, state: SimState, args):
        super().__init__(name="robocon-sim", daemon=True)
        self.state = state
        self.args = args
        self.nav_source = getattr(args, "nav_source", "auto")
        # The native viewer has no dashboard: skip the depth-panel JPEG.
        self.publish_depth_panel = bool(getattr(args, "panels", True))
        # Native RGB-D uses the same GLFW backend as the viewer. Avoid the
        # web minimap EGL renderer in that process (mixing EGL/GLX can stall).
        self.render_web_assets = self.publish_depth_panel
        # Sim -> ROS bridge link (see ros2/camera_bridge.py).  The Conda
        # interpreter cannot host rclpy (ROS 2 Humble is built for CPython
        # 3.10), so the frames leave this process over TCP.
        self.ros_camera = None
        if bool(getattr(args, "ros_camera", False)):
            self.ros_camera = CameraStreamer(port=int(getattr(args, "ros_camera_port", 8765)))
        self.mode = "logistics"
        self.started = False
        self.auto_start_at = None
        self.map_png = b""
        self.last_telemetry = 0.0
        self.last_scan = -1.0
        self.last_score = 0.0
        self.scan_clock = 0.0
        self._last_command = np.zeros(3, dtype=np.float32)
        self.last_reloc_attempt = -10.0
        self.lost_handled = False
        self._last_glim_pose: np.ndarray | None = None
        self._glim_anchor: np.ndarray | None = None
        self.glim_path: deque = deque(maxlen=600)
        self._glim_guard_reason: str | None = None
        self._glim_localizer_delta: float | None = None
        self.robot_cargo_contacts: list[str] = []
        self._robot_cargo_pairs_seen: set[str] = set()
        self.robot_cargo_contact_events = 0
        self.distance = 0.0
        self.last_gt = None
        self.gt_history: deque = deque(maxlen=600)
        self.wall_start = time.monotonic()
        self.tour: ObstacleTour | None = None
        self.tick_durations: deque = deque(maxlen=400)
        self.tick_overruns = 0
        self.control_hz = 0.0
        self.last_rate_report = 0.0

    # ------------------------------------------------------------------ setup
    def load(self):
        if not SCENE.exists():
            scene_builder.build()
        self.model = mujoco.MjModel.from_xml_path(str(SCENE))
        model = self.model
        model.opt.timestep = 0.002
        model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        model.opt.solver = mujoco.mjtSolver.mjSOL_NEWTON
        model.opt.iterations = 100
        if hasattr(model.opt, "ls_iterations"):
            model.opt.ls_iterations = 50
        scene_builder.apply_flat_lighting(model)
        self.data = mujoco.MjData(model)
        self.robot = SdogPolicy(model, self.data, POLICY)
        self.arms = ArmController(model, self.data)
        self.cargo = CargoManager(model, self.data)
        self.planner = ScanPlanner(model, self.data)
        self.lidar = LidarScanner(model, self.data)
        self.lidar3d = LidarScanner3D(model, self.data)
        self.imu_accel_adr, self.imu_gyro_adr = self._sensor_addresses(model)
        self.scoring = RuleScoring()
        debug_known_boxes=getattr(self.args,'debug_known_boxes',False)
        world_type=KnownBoxesWorld if debug_known_boxes else PerceptionWorld
        self.perception = world_type(model, self.data, self.cargo, DepthBoxDetector(
            model, self.data, model_path=getattr(self.args, "yolo_model", DEFAULT_MODEL),
            confidence=getattr(self.args, "yolo_confidence", .25),
            iou=getattr(self.args, "yolo_iou", .45),debug_known_boxes=debug_known_boxes))
        if debug_known_boxes:
            print('[sim] DEBUG box_truth_debug: world boxes/classes/zones; recognition bypassed; depth_geometry calibration retained; selected estimated navigation',flush=True)
        else:
            print(f"[sim] recognition: YOLO OBB {self.perception.detector.yolo.model_path}", flush=True)
        self.perception_clock = 0.0
        self._visual_relocalize_pending = False
        if self.ros_camera is not None:
            try:
                self.ros_camera.start()
                print(f"[sim] camera stream: {self.ros_camera.status()['endpoint']}", flush=True)
            except OSError as exc:
                print(f"[sim] camera stream disabled: {exc}", flush=True)
                self.ros_camera = None
        self.mission = MissionController(self.cargo, self.planner, self.scoring, START_LOGISTICS[:2])
        self.mission.arms = self.arms
        self.mission.debug_arm_truth = getattr(self.args, 'debug_arm_truth', False)
        if self.mission.debug_arm_truth:
            print('[sim] DEBUG arm_truth: pick world XYZ from actual box; IK uses actual base XYZ/quaternion; navigation and XY calibration unchanged', flush=True)
        self.mission.perception = self.perception
        self.mission.refresh_callback = self._refresh_visual
        self.localizer = GLIMLocalizer(START_LOGISTICS[:2], 0.0)
        if self.render_web_assets:
            # mj_saveModel re-packs the model in place; doing it before the
            # native viewer opens leaves GLFW stuck in context creation.
            self._prepare_scene_binary()
        root = pathlib.Path(__file__).resolve().parents[1]
        glim_build_dir = pathlib.Path(
            os.environ.get("ROBOCON_GLIM_BUILD_DIR", root / "build/glim-conda-runtime")
        )
        if not glim_build_dir.is_absolute():
            glim_build_dir = root / glim_build_dir
        self.glim_bridge = GLIMBridge(
            glim_build_dir / "mujoco_glim_bridge",
            root / "slam3d/config",
            glim_build_dir,
        )
        self.glim_pose = None
        self.glim_stamp = None
        self.glim_alignment = None
        self.glim_generation = self.glim_bridge.generation
        self.imu_pending = []
        self.state.config = self._config()
        self.state.map_png = render_map(model, self.data) if self.render_web_assets else b""
        self.spawn = START_LOGISTICS
        self._reset_runtime(first=True)

    def _prepare_scene_binary(self):
        """Export the compiled model for the browser's MuJoCo WASM runtime."""
        try:
            if not MJB.exists() or MJB.stat().st_mtime < SCENE.stat().st_mtime:
                mujoco.mj_saveModel(self.model, str(MJB), None)
            scene_bytes = MJB.read_bytes()
            gz_path = MJB_GZ
            if not gz_path.exists() or gz_path.stat().st_mtime < MJB.stat().st_mtime:
                gz_path.write_bytes(gzip.compress(scene_bytes, compresslevel=6))
            self.state.scene_bytes = scene_bytes
            self.state.scene_gzip = gz_path.read_bytes()
            self.state.scene_version = int(MJB.stat().st_mtime)
            print(
                f"[sim] browser scene: {MJB.name} {len(scene_bytes)/1e6:.1f} MB "
                f"({len(self.state.scene_gzip)/1e6:.1f} MB gzip)",
                flush=True,
            )
        except Exception as exc:  # noqa: BLE001
            print(f"[sim] scene export failed: {type(exc).__name__}: {exc}", flush=True)
            self.state.scene_bytes = b""
            self.state.scene_gzip = b""

    def _config(self):
        return {
            "categories": [{"id": c, "zh": CATEGORY_ZH[c], "color": CATEGORY_COLORS[c]} for c in CATEGORIES],
            "storage": [{"x": cargo.initial[0], "y": cargo.initial[1], "category": cargo.category}
                        for cargo in self.cargo.cargo],
            "storage_slots": [{"x": x, "y": y} for x, y, _ in STORAGE],
            "home": {c: list(HOME[c]) for c in HOME_ORDER},
            "tree": TREE,
            "carry_limit": CARRY_LIMIT,
            "mission_arm_side": MISSION_ARM_SIDE,
            "mission_sequence": list(self.mission.sequence),
            "modes": {k: {"label": v["label"], "short": v["short"], "description": v["description"]} for k, v in MODES.items()},
            "camera": CAMERA_PRESETS,
            "bounds": [-7.35, 14.35, -3.15, 3.15],
            "mission_seconds": MISSION_SECONDS,
            "policy": "sdog_supermimic_flat.onnx · 47 obs · 5-frame history",
            "lidar3d": {
                "profile": LIDAR3D_PROFILE,
                "channels": LIDAR3D_CHANNELS,
                "scan_hz": LIDAR3D_SCAN_HZ,
                "rays_per_scan": LIDAR3D_RAYS_PER_SCAN,
                "max_range_m": LIDAR3D_MAX_RANGE,
                "noise_std_m": LIDAR3D_NOISE_STD,
                "imu_hz": 500.0,
                "hardware_target_point_rate_hz": 200000.0,
            },
            "map_url": "/map.png",
            "scene_url": "/scene.mjb",
            "scene_version": self.state.scene_version,
            "renderer": "mujoco-wasm+three",
            "nav_source": self.nav_source,
            "nq": int(self.model.nq),
            "nmocap": int(self.model.nmocap),
            "cargo": {"mass_kg": CARGO_MASS, "size_m": 2 * CARGO_HALF_SIZE, "rule": "2027 V2.0 §3.2"},
            "perception": {
                "sensor": "box_truth_debug+depth_geometry" if getattr(self.perception,'debug_known_boxes',False) else "mujoco-rgbd+yolo-obb",
                "hz": PERCEPTION_HZ,
                "observation_source": 'box_truth_debug' if getattr(self.perception,'debug_known_boxes',False) else 'yolo_obb',
                "relative_source": 'depth_geometry' if getattr(self.perception,'debug_known_boxes',False) else 'yolo_obb',
                "landmark_source": 'box_truth_debug' if getattr(self.perception,'debug_known_boxes',False) else 'known_layout',
                "recognition_bypassed": getattr(self.perception,'debug_known_boxes',False),
                "calibration_axes": "XY",
                "arm_pick_source": "sim_truth_world" if self.mission.debug_arm_truth else "calibrated_estimate_fixed_height",
                "height_source": "fixed_parameter",
                "configured_base_height": ARM_PICK_BASE_HEIGHT,
                "grasp_body_center_z": ARM_PICK_BODY_CENTER_Z,
                "grasp_contact_body_z": ARM_PICK_BODY_CENTER_Z + CARGO_HALF_SIZE,
                "grasp_hover_body_z": ARM_PICK_BODY_CENTER_Z + CARGO_HALF_SIZE + ARM_HOVER_HEIGHT,
                "mount_m": list(CAMERA_OFFSET),
                "pitch_deg": math.degrees(CAMERA_PITCH),
                "range_m": [0.0, CAMERA_RANGE],
                "model": "obb7/best.pt exported ONNX; RGB-D pinhole camera",
                "fov_deg": [round(math.degrees(CAMERA_FOV_X), 1), round(math.degrees(CAMERA_FOV_Y), 1)],
                "resolution": [CAMERA_WIDTH, CAMERA_HEIGHT],
                "control_source": "camera XY landmark alignment; raw GLIM/2-D yaw; fixed standing/grasp height",
            },
            "arms": {
                "count": 2,
                "joints_per_arm": 4,
                "actuators": 8,
                "upper_m": ARM_LINK_UPPER,
                "fore_m": ARM_LINK_FORE,
                "cup_offset_m": ARM_CUP_OFFSET,
                "carry_box_local_m": list(ARM_CARRY_BOX),
                "effector": "vacuum-cup",
            },
        }

    def _reset_runtime(self, first=False):
        self.state.reset_id = (self.state.reset_id + 1) & 0xFFFFFFFF
        spawn = self.spawn
        self.robot.reset(spawn, 0.0)
        for _ in range(30):
            mujoco.mj_step(self.model, self.data)
        self.cargo.reset()
        self.perception.reset()
        self.perception_clock = 0.0
        self._visual_relocalize_pending = False
        self.state.relocalize_requested = False
        with self.state.lock:
            self.state.depth_jpeg = b""
        pos, quat, _ = self.robot.pose()
        self.arms.reset(pos, quat)
        self.localizer.reset(spawn[:2], 0.0)
        self.mission.reset(spawn[:2])
        self.mission.arms = self.arms
        self.mission.perception = self.perception
        self.mission.refresh_callback = self._refresh_visual
        self.scoring.reset()
        self.started = False
        self.distance = 0.0
        self.last_gt = None
        self.gt_history.clear()
        self.last_scan = -1.0
        self.lidar3d.reset()
        self.imu_pending.clear()
        self.glim_pose = None
        self.glim_stamp = None
        self.glim_alignment = None
        self._last_glim_pose = None
        self._glim_anchor = None
        self.glim_path.clear()
        self._glim_guard_reason = None
        self._glim_localizer_delta = None
        self.robot_cargo_contacts = []
        self._robot_cargo_pairs_seen = set()
        self.robot_cargo_contact_events = 0
        if not first and hasattr(self, "glim_bridge"):
            self.glim_generation = self.glim_bridge.reset()
        self.scan_clock = 0.0
        self._last_command = np.zeros(3, dtype=np.float32)
        self.last_reloc_attempt = -10.0
        self.last_score = 0.0
        self.tour = None
        if self.mode == "obstacle":
            self.tour = ObstacleTour(self.planner, spawn[:2])
        self.auto_start_at = None
        with self.state.lock:
            self.state.error = None
        self._publish_pose()

    @staticmethod
    def _sensor_addresses(model):
        acc_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_accel")
        gyro_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_gyro")
        if acc_id < 0 or gyro_id < 0:
            raise ValueError("MuJoCo scene must define imu_accel and imu_gyro sensors")
        return int(model.sensor_adr[acc_id]), int(model.sensor_adr[gyro_id])

    def _capture_slam_sensors(self):
        stamp = float(self.data.time)
        accel = self.data.sensordata[self.imu_accel_adr:self.imu_accel_adr + 3].copy()
        gyro = self.data.sensordata[self.imu_gyro_adr:self.imu_gyro_adr + 3].copy()
        self.imu_pending.append((stamp, accel, gyro))
        scan = self.lidar3d.capture_step(stamp)
        if scan is not None and self.glim_bridge.submit(self.imu_pending, scan):
            self.imu_pending = []

    def _publish_pose(self):
        """Publish a compact binary pose packet for the WASM/Three.js viewer.

        Layout: uint32 magic, uint32 sequence, uint32 reset id, float64 sim
        time, then float32 qpos, mocap positions and mocap quaternions.  The
        browser runs MuJoCo forward kinematics on these values, so only ~0.5 kB
        per frame crosses the wire instead of a rendered image.
        """
        d = self.data
        qpos = np.asarray(d.qpos, dtype=np.float32).tobytes()
        mocap_pos = np.asarray(d.mocap_pos, dtype=np.float32).tobytes()
        mocap_quat = np.asarray(d.mocap_quat, dtype=np.float32).tobytes()
        with self.state.pose_lock:
            self.state.pose_seq = (self.state.pose_seq + 1) & 0xFFFFFFFF
            header = struct.pack("<IIId", POSE_MAGIC, self.state.pose_seq,
                                 self.state.reset_id, float(d.time))
            self.state.pose_packet = header + qpos + mocap_pos + mocap_quat
            self.state.pose_time = time.monotonic()

    def _switch_mode(self, mode: str):
        if mode not in MODES:
            return
        self.mode = mode
        self.spawn = MODES[mode]["spawn"]
        self._reset_runtime()
        with self.state.lock:
            self.state.paused = False

    # ------------------------------------------------------------------- loop
    def run(self):
        try:
            if not hasattr(self, "model"):
                self.load()
        except Exception as exc:  # noqa: BLE001
            with self.state.lock:
                self.state.error = f"init: {type(exc).__name__}: {exc}"
            print(f"[sim] init failed: {type(exc).__name__}: {exc}", flush=True)
            return
        dt = 0.02
        next_tick = time.perf_counter()
        try:
            while not self.state.stop.is_set():
                now = time.perf_counter()
                if self.state.layout_requested is not None:
                    with self.state.lock:
                        layout = self.state.layout_requested
                        self.state.layout_requested = None
                    self.cargo.set_layout(layout)
                    self.mission.reset(self.spawn[:2])
                    self.perception.reset()
                    self.perception_clock = 0.0
                    self.state.config = self._config()
                    self.state.map_png = render_map(self.model, self.data)
                    with self.state.lock:
                        self.state.layout_confirmed = True
                        self.state.layout_applied.set()
                    self._publish_pose()
                if self.state.reset_requested:
                    with self.state.lock:
                        self.state.reset_requested = False
                    self._reset_runtime()
                if self.state.pending_mode is not None:
                    mode = self.state.pending_mode
                    with self.state.lock:
                        self.state.pending_mode = None
                    self._switch_mode(mode)
                if self.state.paused:
                    time.sleep(0.02)
                    next_tick = time.perf_counter()
                    continue
                if now < next_tick:
                    time.sleep(min(next_tick - now, 0.004))
                    continue
                if now - next_tick > 0.12:
                    next_tick = now
                tick_started = time.perf_counter()
                self._tick(dt)
                tick_elapsed = time.perf_counter() - tick_started
                self.tick_durations.append(tick_elapsed)
                if tick_elapsed > dt:
                    self.tick_overruns += 1
                if len(self.tick_durations) >= 50:
                    self.control_hz = 1.0 / (sum(self.tick_durations) / len(self.tick_durations))
                next_tick += dt
        except Exception as exc:  # noqa: BLE001
            import traceback
            traceback.print_exc()
            with self.state.lock:
                self.state.error = f"runtime: {type(exc).__name__}: {exc}"
        finally:
            if hasattr(self, "perception"):
                self.perception.detector.close()
            self.state.stop.set()
            if getattr(self, "ros_camera", None) is not None:
                self.ros_camera.stop()
            if hasattr(self, "glim_bridge"):
                self.glim_bridge.close()

    def _record_robot_cargo_contacts(self) -> None:
        """Track foot/body contact with cargo for home-zone clearance tuning."""
        hits = []
        for contact in self.data.contact[:self.data.ncon]:
            g1, g2 = int(contact.geom1), int(contact.geom2)
            n1 = self.model.geom(g1).name or ""
            n2 = self.model.geom(g2).name or ""
            if n1.startswith("block_") and not n2.startswith(("arm_", "block_")):
                body = self.model.body(int(self.model.geom_bodyid[g2])).name or ""
            elif n2.startswith("block_") and not n1.startswith(("arm_", "block_")):
                body = self.model.body(int(self.model.geom_bodyid[g1])).name or ""
            else:
                continue
            if not body.startswith(("FL_", "FR_", "RL_", "RR_", "base_link")):
                continue
            pair = f"{body}->{n1 if n1.startswith('block_') else n2}"
            hits.append(pair)
            if pair not in self._robot_cargo_pairs_seen:
                self._robot_cargo_pairs_seen.add(pair)
                self.robot_cargo_contact_events += 1
                self.mission.log(f"机身/足端接触箱体: {pair}", "warn")
        self.robot_cargo_contacts = hits

    def _glim_guard(self) -> bool:
        """Reject a locally consistent but globally wrong GLIM pose.

        Navigation is 3-D only: a pose outside the field, or a single-update
        jump larger than the robot can physically travel, means GLIM has
        re-anchored to a wrong place and the controller must stop.

        The legacy 2-D range-inertial localizer is **not** used as a veto any
        more.  It runs against a self-built submap of a long, feature-poor
        arena (cargo boxes are invisible to it by design), so its along-wall
        translation is unobservable and it drifts by metres while still
        reporting TRACKING.  Comparing it with GLIM therefore produced alarms
        that said "GLIM/2D inconsistent" when GLIM was centimetre-accurate.
        Its distance is still published for diagnostics only.
        """
        if not valid_estimate(self.glim_pose):
            self._glim_guard_reason='GLIM 位姿缺失或含非有限数值'
            return False
        x, y = float(self.glim_pose[0]), float(self.glim_pose[1])
        if not (-7.35 <= x <= 14.35 and -3.15 <= y <= 3.15):
            self._glim_guard_reason = f"GLIM 越界 ({x:.2f},{y:.2f})"
            return False
        jump = None
        if self._last_glim_pose is not None:
            jump = float(np.linalg.norm(self.glim_pose[:2] - self._last_glim_pose[:2]))
            if jump > 0.9:
                self._glim_guard_reason = f"GLIM 位姿跳变 {jump:.2f} m"
                return False
        self._glim_localizer_delta = None
        if self.localizer.status in ("TRACKING", "DEGRADED") and self.localizer.inliers >= 20:
            # Diagnostic only: the 2-D estimate is a drifted shadow of GLIM.
            self._glim_localizer_delta = float(
                np.linalg.norm(self.glim_pose[:2] - self.localizer.pose[:2]))
        self._last_glim_pose = self.glim_pose.copy()
        self._glim_guard_reason = None
        return True

    def _refresh_visual(self, force=False):
        now=float(self.data.time)
        # Mission requests use the same capture + estimate path as regular
        # scans, with no robot.pose()-based world conversion and bounded rate.
        if not force and now-self.perception.last_scan_time<1./PERCEPTION_HZ:
            return
        capture_pos,capture_quat,_=self.robot.pose()
        target=self.mission._current_target()
        self.perception.landmark_target=None if target is None else target.index
        task=self.mission.task
        stage=getattr(getattr(task,'t',None),'state',None)
        self.perception.alignment_locked=getattr(task,'grasp_snapshot',None) is not None
        self.perception.alignment_readonly=(type(task).__name__=='PickTask'
            and stage in ('settle','reach'))
        self.perception.alignment_allow_commit=(type(task).__name__=='PickTask'
            and stage in ('calibrate','align'))
        self.perception.calibration_after_frame=getattr(task,'calibration_after_frame',-1)
        self.perception.calibration_after_stamp=getattr(task,'calibration_after_stamp',-1.)
        self.perception.update(capture_pos,capture_quat,now,
                               estimated_pose=None if self._visual_relocalize_pending else getattr(self,'raw_vision_pose',None),
                               pose_source='relocalizing' if self._visual_relocalize_pending else getattr(self,'vision_source','invalid'),
                               raw_stamp=getattr(self,'raw_vision_stamp',now),generation=getattr(self,'raw_vision_generation',0))
        self.vision_pose=self.perception.context_pose
        self.vision_height=self.perception.base_height
        if self.ros_camera is not None:
            self.ros_camera.push(self.perception.detector.last_rgb,self.perception.detector.last_depth,now,
                                 self.perception.detector.last_obbs,self.perception.camera_detections)
        if self.publish_depth_panel:
            panel=self.perception.panel_jpeg()
            with self.state.lock:
                self.state.depth_jpeg=panel

    def _tick(self, dt):
        st = self.state
        # Actual pose is confined to sensor image generation/physics. The
        # estimated visual pose is selected independently of nav-source below.
        base_pos, base_quat, _ = self.robot.pose()
        # A native GLIM restart gets a new generation.  Drop the stale pose and
        # re-anchor the next estimate to the last accepted 3-D pose instead of
        # jumping the robot back to the spawn point (or onto the drifted 2-D
        # localizer).
        if self.glim_bridge.generation != self.glim_generation:
            self.glim_generation = self.glim_bridge.generation
            # A new estimator generation invalidates visual support identity
            # even if its source label remains "glim" after recovery.
            self.perception.invalidate_context()
            self.glim_pose = None
            self.glim_stamp = None
            self.glim_alignment = None
            self._last_glim_pose = None
            self._glim_guard_reason = None
        if st.relocalize_requested and not self._visual_relocalize_pending:
            # Consume once when queued, before mission control. Execution may
            # wait for the next 10 Hz lidar frame; old-context camera frames
            # cannot reacquire action eligibility during that waiting period.
            st.relocalize_requested=False
            self._visual_relocalize_pending=True
            self.perception.invalidate_context()
            self._last_glim_pose=None
            self._glim_guard_reason=None
        glim_age = math.inf if self.glim_stamp is None else max(0.0, float(self.data.time) - self.glim_stamp)
        glim_guard_ok = self._glim_guard()
        glim_valid = (
            self.glim_pose is not None and glim_age <= 0.75 and glim_guard_ok
        )
        # Navigation pose source.  GLIM remains the production reference; the
        # native-viewer build also accepts the 2-D range-inertial estimate and
        # a simulation-truth pseudo-odometry so the planner can be exercised
        # when no native GLIM process is built (``--nav-source``).
        localizer_valid = self.localizer.status in ('TRACKING','DEGRADED') and valid_estimate(self.localizer.pose)
        self.raw_vision_pose,self.vision_source=select_vision_estimate(
            self.glim_pose,glim_valid,self.localizer.pose,localizer_valid)
        if self.mode=='logistics' and self.nav_source in ('glim','localizer'):
            selected=self.glim_pose if self.nav_source=='glim' else self.localizer.pose
            selected_valid=glim_valid if self.nav_source=='glim' else localizer_valid
            self.raw_vision_pose=np.asarray(selected).copy() if selected_valid else None
            self.vision_source=self.nav_source if selected_valid else 'invalid'
        if self._visual_relocalize_pending:
            self.raw_vision_pose,self.vision_source=None,'relocalizing'
        self.raw_vision_stamp=float(self.glim_stamp) if self.vision_source=='glim' else float(self.data.time)
        self.raw_vision_generation=getattr(self,'glim_generation',0) if self.vision_source=='glim' else 0
        source_changed=self.perception.pose_source!=self.vision_source
        if source_changed:
            self.perception.zone_memories.clear()
        self.vision_pose,self.vision_height=self.perception.prepare_estimate(
            self.raw_vision_pose,self.raw_vision_stamp,float(self.data.time),self.vision_source,self.raw_vision_generation)
        # Invalidation is sticky until ingest() receives a new camera frame.
        # Returning to the old source between scans cannot revive its evidence.
        self.perception.estimator_valid = (self.perception.estimator_valid and
                                          self.vision_pose is not None and not source_changed)
        self.mission.sensor_time = float(self.data.time)
        self.perception_clock += dt
        if self.perception_clock >= 1.0 / PERCEPTION_HZ - 1e-9:
            self._refresh_visual(force=True)
            self.perception_clock = 0.

        truth_pose = np.array([base_pos[0], base_pos[1], quat_to_yaw(base_quat)], dtype=np.float64)
        if self.nav_source == "glim":
            nav_valid, navigation_pose = glim_valid, self.glim_pose
        elif self.nav_source == "localizer":
            nav_valid, navigation_pose = localizer_valid, self.localizer.pose
        elif self.nav_source == "truth":
            nav_valid, navigation_pose = not self.robot.fallen(), truth_pose
        else:                                   # auto: GLIM, then the 2-D estimate
            if glim_valid:
                nav_valid, navigation_pose = True, self.glim_pose
            else:
                nav_valid, navigation_pose = localizer_valid, self.localizer.pose
        self.nav_valid = bool(nav_valid)
        navigating_with_glim = glim_valid and self.nav_source in ("glim", "auto") \
            and navigation_pose is self.glim_pose
        if self.mode=='logistics':
            # Logistics uses one raw source and one XY landmark alignment;
            # vision/grasp share the declared fixed stance height. No truth-velocity
            # extrapolation enters this path, including truth-nav debug requests.
            navigation_pose=self.vision_pose
            nav_valid=valid_estimate(navigation_pose)
            self.nav_valid=bool(nav_valid)
            navigating_with_glim=False
        if navigating_with_glim:
            # Remove the estimator-to-control latency by dead-reckoning the
            # delayed pose over a bounded age (max 0.30 s).
            age = min(max(0.0, float(self.data.time) - self.glim_stamp), 0.30)
            if age > 0.0:
                vx, vy = self.robot.world_velocity()[:2]
                yaw = self.glim_pose[2] + self.robot.yaw_rate_world() * age
                navigation_pose = np.array([
                    self.glim_pose[0] + vx * age,
                    self.glim_pose[1] + vy * age,
                    (yaw + math.pi) % (2.0 * math.pi) - math.pi,
                ])
        # Automatic mission start only for the logistics demo.
        if self.auto_start_at is not None and time.monotonic() >= self.auto_start_at:
            self.auto_start_at = None
            if self.mode == "logistics":
                self.started = True
                self.mission.start()
            elif self.mode == "obstacle" and self.tour is not None:
                self.started = True
                self.tour.start_tour()
        # Native arbitration, stop guards, clipping, arm actuation and policy substeps.
        native_control.control_step(self, bool(nav_valid), navigation_pose, dt)
        self._record_robot_cargo_contacts()
        for record in self.glim_bridge.drain_poses():
            if record.get("generation") != self.glim_generation:
                continue
            raw = np.asarray(record["pose"], dtype=np.float64)
            self.glim_stamp = float(record["stamp"])
            yaw_est = math.atan2(
                2.0 * (raw[6] * raw[5] + raw[3] * raw[4]),
                1.0 - 2.0 * (raw[4] ** 2 + raw[5] ** 2),
            )
            if self.glim_alignment is None:
                angle = -yaw_est
                c, s = math.cos(angle), math.sin(angle)
                aligned_xy = np.array([c * raw[0] - s * raw[1], s * raw[0] + c * raw[1]])
                # The first pose is anchored to the spawn.  A restarted
                # estimator is anchored to the last accepted 3-D pose, never to
                # the drifting 2-D localizer; the latter is only a last resort.
                if self._glim_anchor is not None:
                    anchor = self._glim_anchor[:2]
                else:
                    anchor = self.localizer.pose[:2]
                self.glim_alignment = (angle, anchor[0] - aligned_xy[0], anchor[1] - aligned_xy[1])
            angle, tx, ty = self.glim_alignment
            c, s = math.cos(angle), math.sin(angle)
            self.glim_pose = np.array([
                c * raw[0] - s * raw[1] + tx,
                s * raw[0] + c * raw[1] + ty,
                (yaw_est + angle + math.pi) % (2.0 * math.pi) - math.pi,
            ])
            self._glim_anchor = self.glim_pose.copy()
            if (not self.glim_path
                    or math.hypot(self.glim_pose[0] - self.glim_path[-1][0],
                                  self.glim_pose[1] - self.glim_path[-1][1]) > 0.12):
                self.glim_path.append((float(self.glim_pose[0]), float(self.glim_pose[1])))
        pos, quat, yaw = self.robot.pose()
        gt = np.array([pos[0], pos[1], yaw], dtype=np.float64)
        self.gt_history.append((float(self.data.time), float(pos[0]), float(pos[1]), float(yaw)))
        # Suction/release is owned by the arm tasks; cargo is now a collision
        # body, not a proximity-triggered attachment.
        # Range-inertial localization.
        self.localizer.predict(dt, self.robot.body_velocity(), self.robot.yaw_rate_world())
        self.scan_clock += dt
        if self.scan_clock - self.last_scan >= 0.1 - 1e-9:
            scan = self.lidar.scan(pos, yaw)
            relocalizing=self._visual_relocalize_pending
            if relocalizing:
                self.localizer.relocalize(scan)
            self.localizer.update(scan, gt)
            if relocalizing:
                # Clearing the pending request does not make observations
                # fresh: sticky invalidation lasts until a genuinely
                # new camera frame is ingested using the post-reset estimate.
                self._visual_relocalize_pending=False
            self.last_scan = self.scan_clock
        if self.last_gt is not None:
            self.distance += math.hypot(pos[0] - self.last_gt[0], pos[1] - self.last_gt[1])
        self.last_gt = (pos[0], pos[1])
        self._publish_pose()
        now = time.monotonic()
        if now - self.last_telemetry >= 0.10:
            self.last_telemetry = now
            self._publish_telemetry()

    def _manual_command(self):
        keys = set(self.state.keys)
        turbo = 1.6 if "shift" in keys else 1.0
        if "space" in keys:
            return np.zeros(3, dtype=np.float32)
        yaw_left = int("q" in keys or "j" in keys)
        yaw_right = int("e" in keys or "l" in keys)
        return np.array([
            (int("w" in keys) - int("s" in keys)) * 0.85 * turbo,
            (int("a" in keys) - int("d" in keys)) * 0.45 * turbo,
            (yaw_left - yaw_right) * 1.0 * turbo,
        ], dtype=np.float32)

    def _gt_at(self, stamp: float):
        """Interpolate ground truth at a delayed pose timestamp."""
        if stamp is None or len(self.gt_history) < 2:
            return None
        hist = self.gt_history
        if stamp <= hist[0][0]:
            return hist[0][1], hist[0][2], hist[0][3]
        if stamp >= hist[-1][0]:
            return hist[-1][1], hist[-1][2], hist[-1][3]
        for (t0, x0, y0, w0), (t1, x1, y1, w1) in zip(hist, list(hist)[1:]):
            if t0 <= stamp <= t1:
                a = (stamp - t0) / max(1e-6, t1 - t0)
                dw = (w1 - w0 + math.pi) % (2.0 * math.pi) - math.pi
                return x0 + (x1 - x0) * a, y0 + (y1 - y0) * a, w0 + dw * a
        return None

    def _publish_telemetry(self):
        st = self.state
        pos, quat, yaw = self.robot.pose()
        gt = np.array([pos[0], pos[1], yaw], dtype=np.float64)
        glim_valid = valid_estimate(self.glim_pose) and self.glim_stamp is not None and max(0.0,float(self.data.time)-self.glim_stamp)<=.75
        estimate_pose = self.glim_pose if glim_valid else self.localizer.pose
        scan = self.localizer.last_scan
        aligned = self._gt_at(self.glim_stamp) if self.glim_stamp is not None else None
        step = max(1, len(scan) // 140)
        scan_small = [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in scan[::step]]
        score = self.scoring.evaluate(self.cargo)
        mission_t = self.mission.telemetry()
        if self.mode == "obstacle" and self.tour is not None:
            tour = self.tour.telemetry()
            mission_t.update(tour)
            score = {"total": self.tour.score, "bar": 0, "items": [], "max": sum(p[3] for p in OBSTACLE_ROUTE), "battle": self.tour.score}
        path = []
        target = None
        task = None
        if self.mode == "logistics" and self.mission.task is not None:
            task = mission_t.get("task")
            follower = getattr(self.mission.task, "follower", None)
            if follower is not None and follower.plan is not None:
                path = [[round(x, 2), round(y, 2)] for x, y in follower.plan.points[::2]]
                if follower.plan.points:
                    target = list(follower.plan.points[-1])
        elif self.mode == "obstacle" and self.tour is not None:
            task = mission_t.get("task")
            follower = self.tour.follower
            if follower.plan is not None:
                path = [[round(x, 2), round(y, 2)] for x, y in follower.plan.points[::2]]
                if follower.plan.points:
                    target = list(follower.plan.points[-1])
        telemetry = {
            "ok": True,
            "server_time": time.time(),
            "mode": self.mode,
            "paused": st.paused,
            "started": self.started,
            "layout_confirmed": st.layout_confirmed,
            "sim_time": round(float(self.data.time), 2),
            "wall_time": round(time.monotonic() - self.wall_start, 1),
            "control_hz": round(float(self.control_hz), 1),
            "control_backend": native_control.CONTROL_BACKEND,
            "control_overruns": int(self.tick_overruns),
            "error": st.error,
            "renderer": "mujoco-wasm+three",
            "nav_source": self.nav_source,
            "robot": {
                "gt": [round(float(gt[0]), 3), round(float(gt[1]), 3), round(float((gt[2] + math.pi) % (2 * math.pi) - math.pi), 3)],
                "est": [round(float(estimate_pose[0]), 3), round(float(estimate_pose[1]), 3), round(float((estimate_pose[2] + math.pi) % (2 * math.pi) - math.pi), 3)],
                "z": round(float(pos[2]), 3),
                "tilt": round(self.robot.tilt(), 1),
                "fallen": self.robot.fallen(),
                "velocity": [round(float(v), 2) for v in self.robot.body_velocity()[:2]],
                "command": [round(float(v), 2) for v in self._last_command] if hasattr(self, "_last_command") else [0, 0, 0],
                "yaw_rate": round(self.robot.yaw_rate(), 2),
            },
            "loc": {
                "status": self.localizer.status,
                "inliers": int(self.localizer.inliers),
                "rmse": round(float(self.localizer.rmse), 4),
                "correction": round(float(self.localizer.correction), 3),
                "latency_ms": round(float(self.localizer.latency_ms), 2),
                "error": round(float(math.hypot(self.localizer.pose[0] - gt[0], self.localizer.pose[1] - gt[1])), 4),
                "yaw_error": round(float(abs((self.localizer.pose[2] - gt[2] + math.pi) % (2 * math.pi) - math.pi)), 4),
                "keyframes": len(self.localizer.mapper.poses),
                "loop_closures": self.localizer.mapper.loop_closures,
                "mapped_points": sum(len(scan) for scan in self.localizer.mapper.scans),
                "scan": scan_small,
                "trajectory": [[round(float(x), 2), round(float(y), 2)] for x, y in self.localizer.trajectory[-240:]],
                "glim_trajectory": [[round(float(x), 2), round(float(y), 2)] for x, y in list(self.glim_path)[-240:]],
                "glim_status": self.glim_bridge.status(),
                "glim_pose": None if self.glim_pose is None else [round(float(v), 4) for v in self.glim_pose],
                "glim_stamp": self.glim_stamp,
                "glim_valid": glim_valid,
                "control_source": "manual" if self.mode == "manual" else self.nav_source if getattr(self, "nav_valid", False) else "stopped",
                "glim_latency_ms": None if self.glim_stamp is None else round(max(0.0, self.data.time - self.glim_stamp) * 1000.0, 1),
                "glim_error": None if self.glim_pose is None or aligned is None else round(float(math.hypot(self.glim_pose[0] - aligned[0], self.glim_pose[1] - aligned[1])), 4),
                "glim_yaw_error": None if self.glim_pose is None or aligned is None else round(float(abs((self.glim_pose[2] - aligned[2] + math.pi) % (2 * math.pi) - math.pi)), 4),
                "glim_error_live": None if self.glim_pose is None else round(float(math.hypot(self.glim_pose[0] - gt[0], self.glim_pose[1] - gt[1])), 4),
                "glim_yaw_error_live": None if self.glim_pose is None else round(float(abs((self.glim_pose[2] - gt[2] + math.pi) % (2 * math.pi) - math.pi)), 4),
                "glim_aligned": aligned is not None,
                "guard": self._glim_guard_reason,
                "glim_localizer_delta": None if self._glim_localizer_delta is None else round(float(self._glim_localizer_delta), 3),
            },
            "cargo": self.cargo.snapshot(),
            "arms": [
                {
                    "side": arm.side,
                    "mode": arm.mode,
                    "cup": [round(float(v), 3) for v in self.arms.cup_world(arm.side)],
                    "joints": [round(float(v), 3) for v in self.arms.joints(arm.side)],
                    "reached": bool(self.arms.is_reached(arm.side, 0.08)),
                }
                for arm in self.arms.arms.values()
            ],
            "decision": mission_t,
            "score": score,
            "path": path,
            "target": target,
            "task": task,
            "stats": {
                "distance": round(self.distance, 2),
                "robot_cargo_contacts": self.robot_cargo_contacts,
                "robot_cargo_contact_events": self.robot_cargo_contact_events,
                "carried": self.cargo.carried_count,
                "delivered": sum(1 for c in self.cargo.cargo if c.deposited_zone),
            },
            "camera": {"mode": st.camera_mode},
            "perception": {
                "hz": PERCEPTION_HZ,
                "observation_source": 'box_truth_debug' if getattr(self.perception,'debug_known_boxes',False) else 'yolo_obb',
                "relative_source": 'depth_geometry' if getattr(self.perception,'debug_known_boxes',False) else 'yolo_obb',
                "landmark_source": 'box_truth_debug' if getattr(self.perception,'debug_known_boxes',False) else 'known_layout',
                "recognition_bypassed": getattr(self.perception,'debug_known_boxes',False),
                "age": None if self.perception.last_scan_time < 0 else round(max(0.0, float(self.data.time) - self.perception.last_scan_time), 3),
                "detections": self.perception.snapshot(),
                "world_valid": self.perception.estimator_valid,
                "pose_source": getattr(self,"vision_source","invalid"),
                "raw_pose": None if self.perception.raw_pose is None else self.perception.raw_pose.tolist(),
                "corrected_pose": None if self.perception.context_pose is None else self.perception.context_pose.tolist(),
                "base_height": float(self.perception.base_height),
                "calibration_axes": "XY",
                "arm_pick_source": "sim_truth_world" if self.mission.debug_arm_truth else "calibrated_estimate_fixed_height",
                "height_source": "fixed_parameter",
                "configured_base_height": ARM_PICK_BASE_HEIGHT,
                "grasp_body_center_z": ARM_PICK_BODY_CENTER_Z,
                "grasp_contact_body_z": ARM_PICK_BODY_CENTER_Z + CARGO_HALF_SIZE,
                "grasp_hover_body_z": ARM_PICK_BODY_CENTER_Z + CARGO_HALF_SIZE + ARM_HOVER_HEIGHT,
                "anchor_target": None if self.perception.alignment.accepted is None else self.perception.alignment.accepted.target,
                "anchor_revision": self.perception.alignment.revision,
                "anchor_reason": self.perception.alignment.reason,
                "calibration_stage": getattr(getattr(self.mission.task,'t',None),'state',None),
                "zones": {cat:{"level":obs.level,"coverage":round(obs.coverage,3),"stamp":obs.stamp,
                               "quality":round(obs.quality,3),"reason":obs.reason,"source":obs.source,"epoch":obs.epoch} for cat,obs in ((cat,self.perception.zone(cat,float(self.data.time))) for cat in HOME)},
            },
            "planner": {
                "name": "SCAN-Planner",
                "footprint": {"model": "twin-cylinder", "radius_m": round(self.planner.body.radius, 3),
                              "offset_m": round(self.planner.body.offset, 3), "headings": 8},
                "voxels": {"nx": self.planner.nx, "ny": self.planner.ny, "nz": self.planner.map.nz,
                           "res_m": self.planner.map.res, "dz_m": self.planner.map.dz},
                "stats": dict(self.planner.stats),
                "follower": dict(self.tour.follower.local_stats) if self.tour is not None
                            else (dict(self.mission.task.follower.local_stats)
                                  if self.mission.task is not None and hasattr(self.mission.task, "follower") else {}),
            },
            "config": {"mission_seconds": MISSION_SECONDS},
        }
        with st.lock:
            st.telemetry = telemetry

    def _set_command_for_telemetry(self, cmd):
        self._last_command = cmd


class Handler(BaseHTTPRequestHandler):
    server_version = "Robocon2027Sim/1.0"

    def log_message(self, fmt, *args):
        return

    @property
    def state(self) -> SimState:
        return self.server.state

    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _file(self, path: pathlib.Path, content_type: str):
        try:
            body = path.read_bytes()
        except OSError:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = urlparse(self.path).path
        if path == "/":
            return self._file(WEB / "index.html", "text/html; charset=utf-8")
        if path == "/static/style.css":
            return self._file(WEB / "style.css", "text/css; charset=utf-8")
        if path == "/static/app.js":
            return self._file(WEB / "app.js", "application/javascript; charset=utf-8")
        if path == "/api/perception.jpg":
            body = self.state.depth_jpeg
            if not body:
                self.send_error(503, "waiting for depth frame")
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if path == "/map.png":
            body = self.state.map_png
            self.send_response(200)
            self.send_header("Content-Type", "image/png")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if path == "/api/config":
            return self._json(self.state.config)
        if path == "/api/state":
            with self.state.lock:
                data = self.state.telemetry
            return self._json(data)
        if path == "/scene.mjb":
            accept = self.headers.get("Accept-Encoding", "")
            gz = "gzip" in accept and bool(self.state.scene_gzip)
            body = self.state.scene_gzip if gz else self.state.scene_bytes
            if not body:
                self.send_error(503, "scene binary is still compiling")
                return
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Cache-Control", "no-cache")
            if gz:
                self.send_header("Content-Encoding", "gzip")
                self.send_header("Vary", "Accept-Encoding")
            self.send_header("X-Scene-Version", str(self.state.scene_version))
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if path == "/api/pose":
            with self.state.pose_lock:
                body = self.state.pose_packet
            if not body:
                self.send_error(503, "waiting for first pose")
                return
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if path.startswith("/static/"):
            rel = path[len("/static/"):]
            if not rel or ".." in rel or rel.startswith("/"):
                self.send_error(404)
                return
            if rel.startswith("assets/labels/"):
                label = rel.removeprefix("assets/labels/")
                if label not in {f"{category}.png" for category in CATEGORIES}:
                    self.send_error(404)
                    return
                static_root = (ASSETS / "labels").resolve()
                target = (static_root / label).resolve()
            else:
                static_root = WEB.resolve()
                target = (static_root / rel).resolve()
            try:
                target.relative_to(static_root)
            except ValueError:
                self.send_error(404)
                return
            ext = target.suffix.lower()
            content_type = {
                ".js": "application/javascript; charset=utf-8",
                ".mjs": "application/javascript; charset=utf-8",
                ".css": "text/css; charset=utf-8",
                ".wasm": "application/wasm",
                ".map": "application/json; charset=utf-8",
                ".html": "text/html; charset=utf-8",
                ".json": "application/json; charset=utf-8",
            }.get(ext) or mimetypes.guess_type(str(target))[0] or "application/octet-stream"
            return self._file(target, content_type)
        self.send_error(404)

    def do_POST(self):
        path = urlparse(self.path).path
        try:
            length = min(int(self.headers.get("Content-Length", "0")), 65536)
            payload = json.loads(self.rfile.read(length) or b"{}")
        except (ValueError, json.JSONDecodeError):
            return self._json({"error": "invalid json"}, 400)
        if path == "/api/mission":
            action = payload.get("action")
            with self.state.lock:
                if action == "start":
                    if self.server.sim.started:
                        return self._json({"ok": True, "already": True})
                    if self.server.sim.mode == "logistics" and not self.state.layout_confirmed:
                        return self._json({"error": "请先确认物资布置"}, 409)
                    self.server.sim.auto_start_at = None
                    self.server.sim.started = True
                    self.state.paused = False
                    if self.server.sim.mode == "logistics":
                        self.server.sim.mission.start()
                    elif self.server.sim.tour is not None:
                        self.server.sim.tour.start_tour()
                elif action == "pause":
                    self.state.paused = True
                elif action == "resume":
                    self.state.paused = False
                elif action == "reset":
                    self.state.reset_requested = True
                    self.state.paused = False
                elif action == "relocalize":
                    self.state.relocalize_requested = True
            return self._json({"ok": True})
        if path == "/api/storage-layout":
            raw = payload.get("storage")
            if not isinstance(raw, list) or len(raw) != len(STORAGE):
                return self._json({"error": "需要提供全部 8 个物块位置"}, 400)
            positions = []
            try:
                entries = sorted(raw, key=lambda item: int(item["id"]))
                for index, item in enumerate(entries):
                    if int(item["id"]) != index:
                        raise ValueError("物块编号不完整")
                    x, y = float(item["x"]), float(item["y"])
                    if not (8.1 <= x <= 13.9 and -1.9 <= y <= 1.9):
                        raise ValueError("物块必须位于任务场地内")
                    positions.append((x, y))
                for i, (x, y) in enumerate(positions):
                    for ox, oy in positions[:i]:
                        if abs(x - ox) < 0.2 and abs(y - oy) < 0.2:
                            raise ValueError("物块之间不能重叠")
            except (KeyError, TypeError, ValueError, OverflowError) as exc:
                return self._json({"error": str(exc) or "物块坐标无效"}, 400)
            with self.state.lock:
                if self.server.sim.started or self.server.sim.mode != "logistics":
                    return self._json({"error": "仅可在任务赛启动前编辑物资布置"}, 409)
                self.state.layout_confirmed = False
                self.state.layout_applied.clear()
                self.state.layout_requested = positions
            if not self.state.layout_applied.wait(timeout=3.0):
                return self._json({"error": "仿真未能应用物资布置"}, 503)
            return self._json({"ok": True})
        if path == "/api/mode":
            mode = payload.get("mode")
            if mode not in MODES:
                return self._json({"error": "unknown mode"}, 400)
            with self.state.lock:
                self.state.pending_mode = mode
                self.state.paused = False
            return self._json({"ok": True})
        if path == "/api/camera":
            mode = payload.get("mode")
            with self.state.lock:
                if mode in ("chase", "top", "wide", "orbit"):
                    self.state.camera_mode = mode
                    if mode == "orbit":
                        self.state.orbit_azimuth = float(payload.get("azimuth", self.state.orbit_azimuth))
                        self.state.orbit_elevation = float(payload.get("elevation", self.state.orbit_elevation))
                        self.state.orbit_distance = float(payload.get("distance", self.state.orbit_distance))
                elif mode == "orbit_delta":
                    self.state.camera_mode = "orbit"
                    self.state.orbit_azimuth = (self.state.orbit_azimuth + float(payload.get("dazimuth", 0.0))) % 360.0
                    self.state.orbit_elevation = float(np.clip(self.state.orbit_elevation + float(payload.get("delevation", 0.0)), -88.0, 20.0))
                    self.state.orbit_distance = float(np.clip(self.state.orbit_distance + float(payload.get("ddistance", 0.0)), 1.8, 18.0))
            return self._json({"ok": True})
        if path == "/api/keys":
            keys = payload.get("keys", [])
            valid = {"w", "a", "s", "d", "q", "e", "space", "shift"}
            with self.state.lock:
                self.state.keys = {str(k).lower() for k in keys if str(k).lower() in valid}
            return self._json({"ok": True})
        self.send_error(404)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default=HOST)
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--no-autostart", action="store_true")
    parser.add_argument("--debug-arm-truth", action="store_true",
                        help="debug pick using true box XYZ and true base position/orientation; navigation unchanged")
    parser.add_argument("--nav-source", choices=("auto", "glim", "localizer", "truth"),
                        default="auto", help="navigation pose source (default: auto = GLIM then 2-D)")
    parser.add_argument("--no-open", action="store_true")
    add_yolo_arguments(parser)
    args = parser.parse_args()
    sources = (
        scene_builder.FIELD,
        scene_builder.ROBOT,
        pathlib.Path(scene_builder.__file__),
        pathlib.Path(__file__).with_name("config.py"),
    )
    if not SCENE.exists() or SCENE.stat().st_mtime < max(p.stat().st_mtime for p in sources):
        scene_builder.build()
    state = SimState()
    sim = Simulator(state, args)
    sim.load()
    state.config = sim.state.config
    httpd = ThreadingHTTPServer((args.host, args.port), Handler)
    httpd.daemon_threads = True
    httpd.state = state
    httpd.sim = sim
    sim.start()
    url = f"http://{args.host}:{args.port}/"
    print(f"[sim] ROBOCON 2027 simulator ready: {url}", flush=True)
    print(f"[sim] policy: {POLICY}", flush=True)
    if not (WEB / "vendor/mujoco/mujoco.wasm").is_file():
        print(
            "[sim] warning: browser vendor assets are missing; "
            "run ./scripts/vendor_web_assets.sh",
            flush=True,
        )
    if not args.no_open:
        try:
            import webbrowser
            webbrowser.open(url)
        except Exception:
            pass
    try:
        httpd.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        state.stop.set()
        httpd.shutdown()
        sim.join(timeout=3.0)
        httpd.server_close()


if __name__ == "__main__":
    main()
