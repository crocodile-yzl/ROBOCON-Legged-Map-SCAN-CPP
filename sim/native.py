"""Native MuJoCo frontend for the ROBOCON 2027 S-Dog simulator.

No HTTP server, no browser, no WASM scene streaming: the passive MuJoCo
viewer renders the same ``MjModel`` / ``MjData`` that the 50 Hz control loop
steps, so what you see is the simulator state itself.

Run:
    ./run_sim.sh                      # native viewer, task match (任务赛) from the start zone
    ./run_sim.sh --autostart          # same, but the robot starts walking immediately
    ./run_sim.sh --nav-source auto    # GLIM, falling back to the 2-D estimate
    ./run_sim.sh --ros-camera         # export the depth camera for RViz

Keyboard (focus the viewer window):

    SPACE   start / pause the autonomous run (manual mode: stop the base)
    P       pause / resume
    R       reset the episode
    1 / 2   task match / manual mode
    W A S D / J L   manual drive (press toggles the axis, GLFW reports presses only)
    Q / ESC close the simulation (in manual mode Q is free, ESC closes)
"""
from __future__ import annotations

import argparse
import os
import pathlib
import time

import mujoco
import mujoco.viewer
import numpy as np

from . import scene as scene_builder
from .app import MODES, SimState, Simulator
from .config import POLICY, SCENE
from .yolo_detector import add_yolo_arguments


def _build_if_stale() -> None:
    sources = (
        scene_builder.FIELD,
        scene_builder.ROBOT,
        pathlib.Path(scene_builder.__file__),
        pathlib.Path(__file__).with_name("config.py"),
        pathlib.Path(__file__).with_name("scan_planner.py"),
    )
    if not SCENE.exists() or SCENE.stat().st_mtime < max(p.stat().st_mtime for p in sources):
        scene_builder.build()


def _start_run(sim: Simulator) -> None:
    sim.state.paused = False
    sim.auto_start_at = None
    sim.started = True
    if sim.mode == "logistics":
        sim.mission.start()
    elif sim.mode == "obstacle" and sim.tour is not None:
        sim.tour.start_tour()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("logistics", "manual"), default="logistics",
                        help="logistics = 任务赛 (four boxes to the home slots); manual = drive with WASD")
    parser.add_argument("--nav-source", choices=("auto", "glim", "localizer", "truth"),
                        default="auto",
                        help="truth = simulator pose (no GLIM build needed); "
                             "auto = GLIM then the 2-D estimate")
    parser.add_argument("--autostart", action="store_true", help="start the run immediately")
    parser.add_argument("--debug-arm-truth", action="store_true",
                        help="debug pick using true box XYZ and true base position/orientation; navigation unchanged")
    parser.add_argument("--ros-camera", action="store_true",
                        help="stream the depth camera to ros2/camera_bridge.py (RViz)")
    parser.add_argument("--ros-camera-port", type=int, default=8765,
                        help="TCP port shared with ros2/camera_bridge.py")
    parser.add_argument("--width", type=int, default=1600)
    parser.add_argument("--height", type=int, default=900)
    add_yolo_arguments(parser)
    args = parser.parse_args()
    if os.environ.get("MUJOCO_GL", "glfw").lower() not in ("glfw", ""):
        parser.error("native viewer needs MUJOCO_GL=glfw (use EGL only for headless checks)")
    args.panels = False          # no dashboard: skip the depth-panel JPEG

    _build_if_stale()

    state = SimState()
    sim = Simulator(state, args)
    sim.load()
    if args.mode != "logistics":
        sim._switch_mode(args.mode)

    def on_key(key: int) -> None:
        try:
            ch = chr(key).lower()
        except (TypeError, ValueError):
            return
        if ch in (" ", "\r"):
            if sim.mode == "manual":
                state.keys.clear()               # stop the manual base
                return
            if not sim.started:
                _start_run(sim)
            else:
                state.paused = not state.paused
        elif ch == "p":
            state.paused = not state.paused
        elif ch == "r":
            state.reset_requested = True
            state.paused = False
        elif ch in ("1", "2"):
            state.pending_mode = {"1": "logistics", "2": "manual"}[ch]
            state.paused = False
        elif sim.mode == "manual" and ch in "wasdjl":
            # GLFW delivers presses only, so manual driving toggles each axis:
            # press again to release it.  SPACE stops the base.
            if ch in state.keys:
                state.keys.discard(ch)
            else:
                state.keys.add(ch)
        elif ch in ("q", "\x1b"):
            if ch == "q" and sim.mode == "manual":
                return                         # Q is a manual yaw key in the web UI
            state.stop.set()

    print("[native] ROBOCON 2027 S-Dog · MuJoCo native viewer (no web server)", flush=True)
    print(f"[native] policy: {POLICY.name} · navigation: SCAN-Planner", flush=True)
    print(f"[native] nav pose source: {args.nav_source}", flush=True)
    if args.nav_source == "truth":
        print("[native] note: no GLIM process is used; navigation reads the simulation pose "
              "(local demo only, not the tracked-robot pipeline)", flush=True)
    if args.ros_camera:
        print(f"[native] camera stream: tcp://127.0.0.1:{args.ros_camera_port} "
              "(run ./scripts/run_camera_rviz.sh)", flush=True)
    print("[native] keys: SPACE start/pause · P pause · R reset · 1 task match / 2 manual · Q quit", flush=True)
    print("[native] manual mode: W/A/S/D drive, J/L yaw, SPACE stop (press to toggle, "
          "the viewer only reports key presses); ESC quits in every mode", flush=True)

    try:
        viewer = mujoco.viewer.launch_passive(sim.model, sim.data, key_callback=on_key)
    except Exception as exc:                     # noqa: BLE001
        state.stop.set()
        sim.perception.detector.close()
        raise SystemExit(f"[native] could not open the MuJoCo viewer: "
                         f"{type(exc).__name__}: {exc}") from exc
    # Flat lighting: no shadow map, specular or fog.  ``Simulator.load()``
    # already applied this to the model before the viewer was created; the
    # flags above never existed in MuJoCo's mjtVisFlag enum, so the old loop
    # was a no-op and the 8192 shadow map still ran every frame.
    scene_builder.apply_flat_lighting(sim.model)
    base_id = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    if base_id >= 0:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = base_id
        viewer.cam.distance = 4.6
        viewer.cam.elevation = -30.0
        viewer.cam.azimuth = 90.0

    if args.autostart:
        _start_run(sim)

    # Single-threaded physics.  The passive viewer shares ``sim.data`` with
    # this loop, so the 50 Hz control step and ``sync()`` must never overlap;
    # running the loop here (instead of in Simulator's thread) guarantees that.
    dt = 0.02
    next_tick = time.perf_counter()
    last_text = 0.0
    try:
        while viewer.is_running() and not state.stop.is_set():
            now = time.perf_counter()
            if state.reset_requested:
                state.reset_requested = False
                sim._reset_runtime()
                next_tick = time.perf_counter()
            if state.pending_mode is not None:
                mode = state.pending_mode
                state.pending_mode = None
                sim._switch_mode(mode)
                next_tick = time.perf_counter()
            if state.paused:
                viewer.sync()
                time.sleep(0.02)
                next_tick = time.perf_counter()
                continue
            if now < next_tick:
                viewer.sync()
                time.sleep(min(next_tick - now, 0.008))
                continue
            if now - next_tick > 0.12:
                next_tick = now
            try:
                sim._tick(dt)
            except Exception as exc:             # noqa: BLE001
                import traceback
                traceback.print_exc()
                with state.lock:
                    state.error = f"runtime: {type(exc).__name__}: {exc}"
                state.stop.set()
                break
            viewer.sync()
            next_tick += dt
            wall = time.monotonic()
            if wall - last_text > 0.4:
                last_text = wall
                with state.lock:
                    tele = state.telemetry or {}
                robot = tele.get("robot", {})
                dec = tele.get("decision", {}) or {}
                path = tele.get("path") or []
                planner = tele.get("planner", {}).get("stats", {})
                run = "RUN" if sim.started and not state.paused else (
                    "PAUSE" if state.paused else "IDLE")
                line1 = (f"{MODES[sim.mode]['short']} · {run} · nav={args.nav_source}"
                         f" · t={tele.get('sim_time', 0.0):.1f}s")
                gt = robot.get("gt", [0.0, 0.0, 0.0])
                line2 = (f"{dec.get('action', '-')}/{dec.get('status', '-')}"
                         f" · path {len(path)} pts · A* {planner.get('last_expanded', 0)} nodes"
                         f" · {planner.get('last_ms', 0.0)} ms · replans {planner.get('replans', 0)}"
                         f" · pose ({gt[0]:.2f}, {gt[1]:.2f})")
                try:
                    viewer.set_texts([(
                        mujoco.mjtFontScale.mjFONTSCALE_150,
                        mujoco.mjtGridPos.mjGRID_TOPLEFT,
                        line1, line2)])
                except Exception:                # noqa: BLE001 - overlay is best effort
                    pass
    except KeyboardInterrupt:
        pass
    finally:
        state.stop.set()
        sim.perception.detector.close()
        try:
            viewer.close()
        except Exception:                        # noqa: BLE001
            pass
        if getattr(sim, "ros_camera", None) is not None:
            sim.ros_camera.stop()
        if hasattr(sim, "glim_bridge"):
            sim.glim_bridge.close()
        print("[native] simulator closed", flush=True)
        # GLFW teardown of the passive viewer can fault after close(); exit
        # cleanly instead of letting the interpreter finalise the GL context.
        os._exit(0)


if __name__ == "__main__":
    main()
