"""Bounded real-model native application integration; no truth navigation injection."""
import json
import os
import pathlib
import sys
from types import SimpleNamespace

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
REPORT = ROOT / 'work/native-control'
REPORT.mkdir(parents=True, exist_ok=True)
os.environ.setdefault('MUJOCO_GL', 'egl')
os.environ.setdefault('GLIM_BRIDGE_LOG', str(REPORT / 'glim-smoke.log'))
sys.path.insert(0, str(ROOT))
from sim._native import native
from sim.app import Simulator, SimState
from sim.native import _build_if_stale

sim = Simulator(SimState(), SimpleNamespace(nav_source='auto', panels=False,
                                         debug_arm_truth=True))
try:
    _build_if_stale()
    sim.load()
    assert native.CONTROL_BACKEND == 'cpp'
    assert isinstance(sim.robot, native.SdogPolicy)
    assert isinstance(sim.arms, native.ArmController)
    assert isinstance(sim.planner, native.ScanPlanner)
    assert isinstance(sim.mission, native.MissionController)
    assert tuple(sim.mission.sequence) == (4, 5, 6, 7, 0, 1, 2, 3)
    assert not getattr(sim.perception, 'debug_known_boxes', False)
    assert sim.perception.detector.yolo.model_path.is_file()
    start = float(sim.data.time)
    for _ in range(16):
        sim._tick(.02)
    np.testing.assert_allclose(sim.data.time - start, .32, atol=1e-12)
    assert sim.robot.step_index == 16
    assert np.isfinite(sim.data.qpos).all() and np.isfinite(sim.data.qvel).all()
    assert sim.perception.detector.last_rgb.shape == (360, 640, 3)
    assert sim.perception.detector.last_depth.shape == (360, 640)
    assert sim.perception.last_scan_time > start
    # Invalid/background and out-of-range pixels use NaN in this camera.
    valid_depth = np.isfinite(sim.perception.detector.last_depth)
    assert valid_depth.any()
    assert (sim.perception.detector.last_depth[valid_depth] > 0).all()
    assert np.any(sim.perception.detector.last_rgb > 0)
    sim.started = True
    sim.mission.start()
    for _ in range(10):
        sim._tick(.02)
    sim._publish_telemetry()
    telemetry = sim.state.telemetry
    assert telemetry['ok'] and telemetry['control_backend'] == 'cpp'
    assert sim.nav_source == 'auto'
    assert sim.vision_source in ('localizer', 'glim')
    assert sim.mission.task is not None
    result = dict(backend=native.CONTROL_BACKEND, policy_runtime=sim.robot.runtime_version,
                  ticks=sim.robot.step_index, sim_time=float(sim.data.time),
                  vision_source=sim.vision_source,
                  recognition_bypassed=getattr(sim.perception, 'debug_known_boxes', False),
                  rgb=list(sim.perception.detector.last_rgb.shape),
                  depth=list(sim.perception.detector.last_depth.shape),
                  task=type(sim.mission.task).__name__,
                  task_state=sim.mission.task.t.state)
    sim._reset_runtime()
    assert sim.robot.step_index == 0 and not sim.started
    for _ in range(6):
        sim._tick(.02)
    assert sim.robot.step_index == 6
    assert np.isfinite(sim.data.qpos).all()
    result['reset_ticks'] = sim.robot.step_index
    result['reset_ok'] = True
    print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
    (REPORT / 'application-smoke-metrics.json').write_text(
        json.dumps(result, ensure_ascii=False, indent=2) + '\n')
finally:
    if hasattr(sim, 'perception'):
        sim.perception.detector.close()
    if hasattr(sim, 'glim_bridge'):
        sim.glim_bridge.close()
