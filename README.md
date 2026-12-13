# ROBOCON 2027 Legged Map SCAN — C++ Control

**English** · [简体中文](README.zh-CN.md)

[Documentation index](docs/README.md) · [Current launch guide (中文)](docs/running.md)

A physics-accurate digital twin of the ROBOCON 2027 field: a quadruped driven by a
learned locomotion policy, two joint-driven vacuum-cup arms, a depth camera for box
perception, GLIM LiDAR-inertial localization and **SCAN-Planner** spatial
collision-aware navigation — all simulated in MuJoCo and rendered by the native
MuJoCo viewer (no web server). Locomotion, arm control, planning, mission scheduling and navigation state machines
execute in the C++ extension. Python retains pickup, delivery, scoring and task-state
data, alongside scene setup, RGB-D/YOLO, localization services, telemetry and the viewer.

![Dashboard](docs/media/dashboard.png)

This is the SCAN branch of `ROBOCON-Legged-Map`: navigation replaces the old
occupancy-grid A* with a yaw-aware twin-cylinder footprint, inflated 3-D voxels,
projected A* on a ground-following surface (z-gradient suppression) and a
robot-centric sliding local map. The native extension owns policy inference, arm control, planning and mission logic
on a nominal 50 Hz control step, with RGB-D inference at 5 Hz; `./run_sim.sh` builds the extension
when needed and opens the native `mujoco.viewer` window on the very same `mjData`.

---

## At a glance

| | |
| --- | --- |
| Control rate | 50 Hz (physics 500 Hz, implicit-fast integrator) |
| Locomotion | S-Dog SuperMimic blind velocity policy, ONNX, 47 obs × 5-frame history |
| Arms | 2 × 4-DoF (yaw / shoulder / elbow / wrist), position actuators, vacuum cups |
| Perception | Rendered RGB-D + YOLO OBB, 640 × 360, 89.2° × 58°, 5 Hz, 3 m axial range |
| Localization | GLIM CPU (GICP odometry, sub-maps, pose-graph loop closure), 16-beam / 10 Hz LiDAR + 500 Hz IMU |
| Cargo | 8 × 200 mm / 0.3 kg boxes, right-arm carry limit 1, floor placement workflow |
| Field | 14 m × 6 m task arena plus the adjacent storage bay |
| Runtime | CPU control; CUDA is not required. ROS 2 is optional for the camera bridge and RViz |

## Feature tour

### Mission mode — autonomous cargo logistics

Autonomous logistics uses only the **right arm (`side=-1`)**, carrying **one box per trip**.
With map x pointing right and y up, the confirmed layout is frozen in right-to-left
column order, bottom-to-top within each column. The default box IDs are
**4 → 5 → 6 → 7 → 0 → 1 → 2 → 3**. Each pickup is followed immediately by delivery
to the visually identified category's home zone; no second box is collected en route.
An unobserved current box triggers observation of that box only. A failed observation,
pickup or delivery stops the sequence until reset, rather than skipping ahead.
Only a completed delivery with the corresponding box released advances the sequence.
Confirming a new layout/reset rebuilds it; live box movement never reorders it.
`ROBOCON_CARRY_LIMIT` cannot restore pairing or enable a second carried box. The left arm remains in the scene
but is not selected by autonomous tasks. The 180 s match limit and visual/support
safety gates still apply. The current CPP workflow implements floor placement; stacking is out of scope, and a
complete eight-box run has not been validated.

![Storage area](docs/media/storage.png)

### Suction arms — real joints, real contact

Each arm is a four-joint chain rooted on `base_link`; the wrist keeps the cup face
vertical (`wrist = -(yaw + shoulder + elbow)`). Grasping activates a rigid MuJoCo
`weld` whose relative pose is measured at the instant the cup touches the box, so the
box follows the cup in **both** position and orientation while keeping every external
collision (robot body, legs, other cargo, walls, floor).

![Dual-arm carry](docs/media/arm-carry.gif)

### RGB-D camera and four-class YOLO OBB

The front camera optical center is `(0.23, 0, 0.04) m` in `base_link`, ahead of
the front legs, pitched 20° down. It renders aligned RGB and axial depth at
640 × 360, 89.2° × 58°, up to 3 m, with a configured 5 Hz scan rate. Renderer, housing, ROS CameraInfo/TF
and dashboard use the calibration in `sim/config.py`. The actual
four-class model exported from `obb7/weights/best.pt` recognizes printed label
faces; connected depth planes and observed physical edges constrain each 200 mm
cube center. A printed label centroid is never used as its face center.
After coarse navigation, two qualified RGB-D frames use the fixed known box center
to correct robot translation and height, preserving estimated yaw. Navigation,
vision and body-frame grasp share that correction; the box map stays fixed.
Parking inside the validated right-arm workspace precedes a 0.4 s zero-command estimated-pose stability window
and contact/hover IK checks. Reach freezes the target, class and estimate context;
brief occlusion cannot move the target. Only the right arm is used.
Recognition uses pixels, without geometry IDs, material names or color metadata
as classification fallbacks. One fixed uniform 0.85 content scale on gray padding
feeds ONNX Runtime once per frame; its exact inverse returns OBBs to original
RGB-D pixels, with padding predictions removed before unchanged rotated NMS.

The configured 5 Hz rate is not a measured throughput guarantee. Home occupancy
comes from depth support observations; a low camera may leave second-layer support
unknown. Rendering, localization inputs, world placement/carry control, contact
coverage and physics/scoring retain simulation assumptions. The C++ migration has
passed its maintained focused tests and a bounded application smoke check; neither
result establishes a complete eight-box physical run.
See [model configuration and validation](docs/yolo-perception.md) for gates,
remaining limitations and model replacement.

![Depth camera](docs/media/depth.png)

### GLIM 3D LiDAR-inertial localization

A 16-beam, 10 Hz spinning-LiDAR model and a 500 Hz IMU are piped to a native GLIM
process (separate CPU process, binary IPC). Navigation uses only the GLIM pose; a
guard rejects out-of-field poses and single-update jumps larger than the robot can
travel, and the controller stops when the pose is stale instead of driving blind.

### Live dashboard

Decision tree, box inventory and score, GLIM health, LiDAR map, depth camera, motor
commands and mission log are all live. A legacy 2D range-inertial estimate is kept as
a diagnostic only.

![Mission capture](docs/media/mission.gif)

### Modes

| Mode | What it does |
| --- | --- |
| **Mission** | 8-box logistics run with the rule-book scoring tree |
| **Manual** | WASD translation and J/L yaw, for free exploration |

## Quick start

Supported baseline: Linux x86-64, Python 3.12, CMake and a C++17 compiler.
Install Python development/venv packages and the OpenGL/EGL libraries. The viewer
needs a graphical desktop; ROS 2 and GLIM are optional.

```bash
git clone https://github.com/crocodile-yzl/ROBOCON-Legged-Map-SCAN-CPP.git
cd ROBOCON-Legged-Map-SCAN-CPP
python3.12 -m venv .venv
./.venv/bin/python -m pip install -r requirements-native.txt
export ROBOCON_CONTROL_PYTHON="$PWD/.venv/bin/python"
./scripts/build_native_control.sh
./run_sim.sh --nav-source auto --autostart
```

`run_sim.sh` builds the C++ extension before opening the native MuJoCo viewer.
`auto` uses GLIM when it is available and otherwise falls back to the localizer
estimate. YOLO loads the bundled four-class ONNX model. Press **Space** to start or
pause, **R** to reset and **Q** to quit. Omit `--autostart` to inspect the scene
before starting.

For the current grasp-debug configuration, use:

```bash
./run_sim.sh --debug-arm-truth --nav-source auto --autostart
```

This uses simulated box and base truth for grasp control; navigation and placement
continue using estimated localization and calibration. Do not add
`--debug-known-boxes` when testing YOLO recognition.

## Installation

### Requirements

- Linux x86-64 (developed on Ubuntu 24.04), `glibc >= 2.28`
- [Miniforge / Miniconda](https://conda-forge.org/download/) on `PATH`
- `git`, `cmake`, a C++17 compiler, `ldd`
- A WebGL2-capable browser
- No GPU and no CUDA Toolkit are required

### One-command setup

`scripts/setup_env.sh` creates **one** Conda environment at `build/robocon-env`
(Python 3.12, MuJoCo 3.17, ONNX Runtime and build toolchain), then builds the CPU GLIM
chain into `build/`. The C++ control extension is compiled separately with
`./scripts/build_native_control.sh` using `ROBOCON_CONTROL_PYTHON` or the project
Conda interpreter:

```bash
./scripts/setup_env.sh                # full: Python + CPU GLIM + validation
./scripts/setup_env.sh --python-only  # Python only, GLIM skipped
```

The script is idempotent: an existing environment is reused. A separate local venv
can instead be used for the simulator and C++ extension when GLIM is not needed; see
[Quick start](#quick-start).

### What the full setup builds

| Path (all git-ignored) | Contents |
| --- | --- |
| `build/robocon-env/` | the single Conda environment used by every command |
| `build/glim-upstream/` | pinned GLIM source (`1a197c9`) |
| `build/glim-conda-source/` | GLIM source with this repo's API patches |
| `build/glim-conda-deps/` | CPU `gtsam_points` install |
| `build/glim-conda-runtime/` | `mujoco_glim_bridge` binary and shared libraries |
| `native/build/` | C++ control extension and CMake artifacts |

Environment pins live in [`slam3d/native-environment.yml`](slam3d/native-environment.yml);
build details and troubleshooting are in
[`docs/reproduction.md`](docs/reproduction.md) (Chinese) and
[`slam3d/README.md`](slam3d/README.md).

### Verify the installation

```bash
./scripts/with_project_env.sh python tests/check_sim.py   # scene + arm + grasp checks
./scripts/test_native_control.sh                         # maintained C++ control gate
./scripts/with_project_env.sh python tests/check_native_control.py
./slam3d/validate_glim.sh                                   # GLIM runtime dependency check
```

`check_sim.py` builds the scene, drives both arms through a real top grasp, and
asserts cup placement, link clearance, rigid grasp behaviour and stow height.

### Browser assets

`sim/web/vendor/` (Three.js + MuJoCo WASM) is not committed. It is already present in
a normal checkout; after a fresh clone run:

```bash
./scripts/vendor_web_assets.sh
```

The script fetches the exact npm versions that match the Python MuJoCo wheel.

### Run — native viewer (default)

```bash
./run_sim.sh                              # 任务赛，等待空格启动
./run_sim.sh --autostart                   # start the task run right away
./run_sim.sh --nav-source auto            # GLIM, falling back to the 2-D estimate
```

`run_sim.sh` builds and loads the C++ control extension, then runs `python -m sim.native`,
which opens the passive MuJoCo viewer directly (no HTTP server, no WASM scene stream). Keys: `SPACE` start/pause (stop the base in
manual mode), `P` pause, `R` reset, `1/2` 任务赛 / manual,
manual `W/A/S/D` + `J/L` yaw (press toggles), `Q`/`ESC` quit.
The legacy browser frontend is still available as
`python -m sim.app --port 8731 --no-open`.

Run commands through `scripts/with_project_env.sh` or `run_sim.sh`. By default,
the launcher uses `build/robocon-env`; setting `ROBOCON_CONTROL_PYTHON` selects a
Python 3.12 venv for the simulator and native extension without requiring the GLIM
Conda environment. The launcher checks the requested interpreter and its runtime
dependencies before starting.

## Camera in RViz (ROS 2 Humble or Jazzy)

The simulator's depth camera can be watched in RViz.  The sim runs in the Conda
environment (Python 3.12) while ROS 2 is built for the system Python of the
selected distribution (Python 3.10 on Ubuntu 22.04/Humble or Python 3.12 on
Ubuntu 24.04/Jazzy), so a single process cannot own both: the sim exports
frames over a loopback TCP link and `ros2/camera_bridge.py` republishes them as
ROS messages. `scripts/run_camera_rviz.sh` auto-detects Jazzy or Humble; use
`ROBOCON_ROS_SETUP` and `ROBOCON_ROS_PYTHON` to override that selection.

```bash
# terminal 1: simulator with the camera link open
./run_sim.sh --ros-camera --autostart
# terminal 2: bridge + RViz with ros2/rviz/camera.rviz
./scripts/run_camera_rviz.sh
# or both at once
./scripts/run_camera_rviz.sh --with-sim
```

| Topic | Type | Notes |
| --- | --- | --- |
| `/camera/yolo/image` | `sensor_msgs/Image` | RGB with all YOLO OBBs, categories and confidence, including detections without depth |
| `/camera/yolo/markers` | `visualization_msgs/MarkerArray` | optical-frame XYZ and labels when depth is available; cleared each frame, 2 s lifetime |
| `/camera/yolo/detections` | `std_msgs/String` | JSON: stream frame, simulation source stamp, ROS stamp, OBBs and optional optical XYZ |
| `/camera/color/image_raw` | `sensor_msgs/Image` | `rgb8`, 640 × 360 |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | plumb_bob, 89.2° × 58° |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | `32FC1` axial metres, NaN outside camera range |
| `/camera/depth/colorized` | `sensor_msgs/Image` | 0–3 m turbo preview for the Image display |
| `/camera/depth/points` | `sensor_msgs/PointCloud2` | xyz + rgb, frame `camera_optical_frame` |

`ROS_DOMAIN_ID=42` is used by the launcher; set it yourself if you change it. The
camera runs at 5 Hz in simulation time; wall-clock throughput depends on rendering and inference.
To move off 8765, use `./run_sim.sh --ros-camera --ros-camera-port 8766` and
`./scripts/run_camera_rviz.sh --port 8766`, or
`./scripts/run_camera_rviz.sh --with-sim --port 8766 -- --mode manual`.
The bridge reuses the simulator's inference and publishes a calibrated static optical TF;
RViz highlights the detection overlay alongside raw RGB, depth and the point cloud. Box colour / label
specs are in [docs/box-label-guide.md](docs/box-label-guide.md).

### ROS 2 Jazzy in Docker

The camera bridge and RViz have been verified in an Ubuntu 24.04 / ROS 2 Jazzy
container. Keep MuJoCo on the host and use the container for the ROS 2 bridge
and RViz.

On the host:

```bash
cd ~/ROBOCON-Legged-Map-SCAN-CPP
./run_sim.sh --ros-camera --debug-arm-truth --nav-source auto --autostart
```

In another host terminal:

```bash
docker start ros2-jazzy-docker-ros2-1
xhost +SI:localuser:root
docker exec -it ros2-jazzy-docker-ros2-1 bash
```

Inside the container:

```bash
cd /workspace/ROBOCON-Legged-Map-SCAN-CPP
source /opt/ros/jazzy/setup.bash
./scripts/run_camera_rviz.sh
```

If RViz reports `cannot open DISPLAY=:1`, grant X11 access on the host with
`xhost +SI:localuser:root`, then verify the container can reach the display:

```bash
xdpyinfo -display "$DISPLAY" >/dev/null && echo "X11 OK"
```

The tested container mounts `/tmp/.X11-unix` and uses `DISPLAY=:1`. Use the
host's actual `DISPLAY` value when it differs. The container must also be able
to reach the simulator TCP camera port (default `8765`); host networking is
the simplest setup.


## Command reference

| Command | Purpose |
| --- | --- |
| `./run_sim.sh [--mode ...] [--nav-source ...] [--autostart]` | simulator + native MuJoCo viewer (no web server) |
| `./scripts/run_camera_rviz.sh [--with-sim] [--bridge-only] [--rviz-only]` | ROS 2 bridge + RViz camera view |
| `./scripts/with_project_env.sh python tests/check_planner.py` | SCAN-Planner acceptance (9 routes, continuous footprint re-check) |
| `./scripts/setup_env.sh [--python-only]` | create the Conda env, optionally build CPU GLIM |
| `./scripts/build_native_control.sh` | build the C++ locomotion, arm, planner, mission and runtime extension |
| `./scripts/test_native_control.sh` | run the maintained C++ control tests |
| `./scripts/with_project_env.sh <cmd>` | run any command inside the project environment |
| `./scripts/with_project_env.sh python tests/check_sim.py` | scene / arm / grasp acceptance checks |
| `./scripts/with_project_env.sh python scripts/record_mission.py --out build/recordings/mission.mp4` | render an offscreen 1080p mission video |
| `./scripts/vendor_web_assets.sh` | fetch Three.js + MuJoCo WASM into `sim/web/vendor/` |
| `./scripts/cleanup_envs.sh [--apply]` | list (or delete) legacy env/build trees |
| `./slam3d/build_glim.sh` | rebuild just the CPU GLIM bridge |
| `./slam3d/validate_glim.sh` | verify the GLIM binary's shared libraries |
| `./scripts/with_project_env.sh python slam3d/replay_mujoco.py` | replay recorded scans through GLIM |

Useful simulator flags: `--port`, `--host`, `--width`, `--height`, `--no-open`,
`--no-autostart`.

## Decoupled control modules

[`sim/mission.py`](sim/mission.py) is the shared mission API. It combines the handwritten
C++ state machines with retained Python tasks; `native/mission.cpp` no longer owns
the entire mission. Edit the implementation listed below for each behavior.

| Module / class | Implementation | Source | Responsibility |
| --- | --- | --- | --- |
| `MissionController` | Handwritten C++ | [native/mission_controller.cpp](native/mission_controller.cpp) | Ordered box selection, task hand-offs, completion and failure handling |
| `ObserveTask` | Handwritten C++ | [native/mission_observe.cpp](native/mission_observe.cpp) | Reach the current box observation station and wait for fresh class, depth and pose |
| `ReturnToPickupTask` | Handwritten C++ | [native/mission_return_to_pickup.cpp](native/mission_return_to_pickup.cpp) | Turn after delivery and navigate to the next box observation station |
| `ReturnTask` | Handwritten C++ | [native/mission_return.cpp](native/mission_return.cpp) | Independent return-to-start task |
| `ObstacleTour` | Handwritten C++ | [native/mission_obstacle_tour.cpp](native/mission_obstacle_tour.cpp) | Obstacle checkpoints, planning and following; not executed by the default logistics mission |
| `PickTask` | Retained Python | [sim/mission_python.py](sim/mission_python.py) | Approach, XY calibration, parking, reach, contact and lift |
| `DeliverTask` | Retained Python | [sim/mission_python.py](sim/mission_python.py) | Navigate to a home zone, calibrate from a patch, lower, release, stow and briefly retreat |
| `RuleScoring` | Retained Python | [sim/mission_python.py](sim/mission_python.py) | Score and penalty records |
| `TaskState` | Retained Python | [sim/mission_python.py](sim/mission_python.py) | Task state, target, path, timing and status data |
| Shared mission helpers | Generated C++ | [native/mission.cpp](native/mission.cpp) | Body-frame pickup targets, coordinate commands, angle and pose helpers; generator maintained |
| Mission API and bindings | Python / C++ | [sim/mission.py](sim/mission.py), [native/module.cpp](native/module.cpp) | Shared construction/import API and extension registration |

The four retained Python classes share one source file. C++ modules use Python objects
and services through pybind11, so this remains a mixed runtime requiring Python.

| Supporting module | Implementation | Source | Responsibility |
| --- | --- | --- | --- |
| Locomotion | C++ | [native/robot.cpp](native/robot.cpp) | Observations, history, ONNX inference, PD torque and physics substeps |
| Arm control | C++ | [native/arms.cpp](native/arms.cpp) | IK/FK, motion stages, joint limits, coverage and reach checks; called by Python pickup/delivery tasks |
| Navigation | C++ | [native/planning.cpp](native/planning.cpp) | Spatial map, collision footprint, A*, local following and stall detection |
| Runtime arbitration | C++ | [native/runtime.cpp](native/runtime.cpp) | Select commands, handle invalid localization, limit speeds and advance arms/locomotion |
| Control API facades | Python | [sim/robot.py](sim/robot.py), [sim/arms.py](sim/arms.py), [sim/scan_planner.py](sim/scan_planner.py) | Expose compiled classes/functions to existing callers |
| Camera perception | Python | [sim/perception.py](sim/perception.py), [sim/yolo_detector.py](sim/yolo_detector.py) | RGB-D rendering, YOLO OBB inference, depth fitting and box association |
| Pickup/place calibration | Python | [sim/landmark_localization.py](sim/landmark_localization.py), [sim/place_calibration.py](sim/place_calibration.py), [sim/zone_patch_detector.py](sim/zone_patch_detector.py) | Box-based XY localization, placement patch filtering and local anchors |
| Localization | Python / external C++ process | [sim/localization.py](sim/localization.py), [sim/glim_bridge.py](sim/glim_bridge.py), [slam3d/](slam3d/) | Local estimation, sensor models and optional GLIM communication |
| Simulator and entities | Python | [sim/native.py](sim/native.py), [sim/app.py](sim/app.py), [sim/scene.py](sim/scene.py), [sim/cargo.py](sim/cargo.py) | Viewer, scheduling, scene composition, cargo attachment and release |
| Optional ROS visualization | Python / configuration | [sim/ros_camera.py](sim/ros_camera.py), [ros2/](ros2/) | Camera TCP stream, ROS 2 bridge and RViz configuration |

Launch path: `run_sim.sh → build extension → sim.native → Simulator → native/runtime.cpp → MissionController → selected task`.
Tasks request base velocities from the planner and manipulation from the arm controller.
`--debug-arm-truth` changes the pickup coordinate source while keeping this same task implementation.
See [module details](docs/modules.md) and [C++ control](docs/cpp-control.md).

## Project layout

| Path | Responsibility |
| --- | --- |
| [`native/`](native) | C++ locomotion, arms, planner, mission and runtime control |
| [`sim/app.py`](sim/app.py) | simulator loop, telemetry, GLIM pose integration (web UI is legacy) |
| [`sim/native.py`](sim/native.py) | native MuJoCo viewer entry point |
| [`sim/scan_planner.py`](sim/scan_planner.py) | Python compatibility surface for the native SCAN-Planner |
| [`sim/scene.py`](sim/scene.py) | composes `scene.xml` from field + robot + arms + cargo |
| [`sim/robot.py`](sim/robot.py) | Python compatibility surface for the native SuperMimic controller |
| [`sim/arms.py`](sim/arms.py) | Python compatibility surface for native arm IK, cup pose and grasp coverage |
| [`sim/cargo.py`](sim/cargo.py) | box bodies, weld-based grasp, release, stacking state |
| [`sim/mission.py`](sim/mission.py) | mission API combining Python pick/deliver tasks with native mission states |
| [`sim/mission_python.py`](sim/mission_python.py) | Python scoring, task state, pickup and delivery implementations |
| [`sim/perception.py`](sim/perception.py) | rendered RGB-D camera, YOLO OBB, depth fitting, association |
| [`sim/localization.py`](sim/localization.py) | 3D LiDAR/IMU sensor models, GLIM front-end glue, 2D diagnostic localizer |
| [`sim/glim_bridge.py`](sim/glim_bridge.py) | bounded IPC bridge to the native GLIM process |
| [`sim/minimap.py`](sim/minimap.py) | rendered tactical field map |
| [`sim/config.py`](sim/config.py) | geometry, ports, scoring and sensor constants |
| [`sim/web/`](sim/web) | dashboard (`index.html`, `app.js`) and MuJoCo WASM + Three.js viewer |
| [`slam3d/`](slam3d) | GLIM build, patches, configs and validation |
| [`scripts/`](scripts) | environment setup, checks, recording, asset vendoring |

## How it works

1. **Sensor step.** Every 20 ms the C++ control loop advances ten physics steps of 2 ms,
   collecting 500 Hz IMU samples and a 10 Hz spinning-LiDAR scan.
2. **Localization.** Scans and IMU samples are streamed to the GLIM process over a
   bounded queue; returned 6-DoF poses are re-anchored into the field frame and
   dead-reckoned over their age for control.
3. **Decision.** The C++ scheduler selects the current box and hands off to observation,
   Python pickup/delivery, and C++ return tasks. Tasks use the C++ planner and arm controller.
4. **Manipulation.** Native arm IK targets a world-space cup pose; a grasp is accepted only
   when the cup rim is fully inside the 200 mm box top, then a rigid weld carries it.
5. **Rendering.** `qpos` (plus mocap-free arms) is published at 50 Hz; the browser
   runs `mj_kinematics` and draws the scene with PBR materials and shadows.

## HTTP API

The dashboard is a thin client over a small JSON API — handy for scripting:

| Endpoint | Method | Purpose |
| --- | --- | --- |
| `/api/config` | GET | field layout, modes, categories, camera presets |
| `/api/state` | GET | full telemetry (pose, GLIM, cargo, arms, score, logs) |
| `/api/pose` | GET | binary pose packet for the WASM viewer |
| `/api/mission` | POST | `start` / `pause` / `resume` / `reset` / `relocalize` |
| `/api/storage-layout` | POST | confirm the 8 storage positions before a run |
| `/api/mode` | POST | `logistics` / `obstacle` / `manual` |
| `/api/camera` | POST | `chase` / `top` / `wide` / `orbit` (+ orbit deltas) |
| `/api/keys` | POST | manual driving keys |
| `/scene.mjb`, `/map.png`, `/api/perception.jpg` | GET | compiled model, tactical map, depth panel |

## Configuration

Most constants live in [`sim/config.py`](sim/config.py): arena and storage layout,
home zones, arm dimensions and stand-offs, grasp tolerances, LiDAR profile
(`ROBOCON_LIDAR_PROFILE` = `realtime` / `balanced` / `high_fidelity`), camera presets,
command envelope, mission duration and score values.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| Page stuck on “loading MuJoCo WASM” | `sim/web/vendor/`, `/scene.mjb`, browser console; run `./scripts/vendor_web_assets.sh` |
| Localization stuck at “initializing” | `glim_status.error`, `/tmp/robocon-glim-bridge.log`, `./slam3d/validate_glim.sh` |
| Autonomous mode sends zero velocity | pose age / `glim_valid`; a stale pose stops the base by design |
| Dropped scans keep rising | CPU load or lidar ray budget; do not enlarge the queue |
| Port already in use | `ss -ltnp`; pick another `--port` |

## License

The simulator code in this repository is provided for the ROBOCON 2027 team.
Third-party components keep their own licenses: MuJoCo (Apache-2.0), Three.js (MIT),
GLIM (MIT), gtsam_points (MIT). Box label images are cropped from the ROBOCON 2027
rule book for this simulation only.
