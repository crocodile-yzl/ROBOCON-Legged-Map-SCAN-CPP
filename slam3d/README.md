# Optional GLIM 3D SLAM Integration

This directory contains the CPU GLIM backend and its MuJoCo sensor adapter.
GLIM is optional: the supported Python 3.12 venv setup in the
[project README](../README.md) can run the simulator with the localizer estimate.
Choose the navigation source explicitly:

| Flag | Behavior |
| --- | --- |
| `--nav-source auto` | Prefer available GLIM; otherwise use the localizer estimate |
| `--nav-source glim` | Require valid GLIM poses; autonomous control stops while initialization or stale/invalid poses prevent use |
| `--nav-source localizer` | Use the localizer estimate |

Current launch, truth-debug flags, XY calibration and RViz instructions are in the
[run guide](../docs/running.md). The current mission is right-arm, single-box ground
placement; older dual-arm/stacking results are historical records.

## Build the complete CPU GLIM environment

Commands below run from the repository root with Miniforge or Miniconda available.
This optional route prepares the Conda environment at `build/robocon-env/`, fetches
fixed GLIM and `gtsam_points` revisions, builds CPU modules, checks runtime libraries
and runs a sensor replay. It is separate from the minimum venv setup.

```bash
# Select the complete Conda setup instead of an explicit venv interpreter.
unset ROBOCON_CONTROL_PYTHON
./scripts/setup_env.sh
./scripts/with_project_env.sh ./slam3d/validate_glim.sh
./run_sim.sh --nav-source glim --autostart
```

Build output stays under the ignored `build/` directory. To build individual
components through this Conda route, keep `ROBOCON_CONTROL_PYTHON` unset:

```bash
./scripts/with_project_env.sh ./scripts/build_gtsam_points_cpu.sh
GTSAM_POINTS_DIR=build/glim-conda-deps/lib/cmake/gtsam_points \
  ./scripts/with_project_env.sh ./slam3d/build_glim.sh
GLIM_BUILD_DIR=build/glim-conda-runtime \
  ./scripts/with_project_env.sh ./slam3d/validate_glim.sh
```

The Conda package set is described by [native-environment.yml](native-environment.yml).
That toolchain uses a glibc 2.28 sysroot. The build sets `BUILD_WITH_CUDA=OFF` and
disables the optional GLIM viewer and OpenCV. ROS 2 is not required to build the
GLIM core. These settings do not establish validation on every Linux distribution.

To return to the supported local venv interpreter, set
`export ROBOCON_CONTROL_PYTHON="$PWD/.venv/bin/python"` and rebuild the native control
extension with that interpreter before launching. A venv is not a legacy directory
to remove. Keep local environment/build outputs outside version control; this guide
provides no automatic deletion step.

## Runtime sensor bridge

MuJoCo emits a 10 Hz 3D ray-cast scan with per-point acquisition times and 500 Hz
accelerometer/gyro samples from a shared sensor site. The default `balanced`
profile uses 20,000 rays per frame; `high_fidelity` raises the budget to 70,400 rays
for sensor-load tests. The ray budget exceeds the returned point count because
many rays miss the field. Azimuths use a deterministic low-repetition sequence to
approximate the Mid-360 non-repetitive scan pattern.

The Python adapter batches scans and IMU samples into a bounded queue.
`mujoco_glim_bridge` performs GLIM preprocessing, CPU GICP/IMU odometry,
asynchronous submap generation and CPU GICP pose-graph loop matching outside the
physics thread. Simulation truth is separate from the scan/IMU estimator input.
When GLIM is selected, navigation consumes its aligned XY/yaw pose; reset restarts
the bridge and isolates old asynchronous records by generation. Path-stall
detection and bounded replanning remain enabled.

## Verification

From the repository root, with the complete Conda route selected:

```bash
unset ROBOCON_CONTROL_PYTHON
./scripts/with_project_env.sh ./slam3d/validate_glim.sh
./scripts/with_project_env.sh python slam3d/replay_mujoco.py --duration 24
```

The replay advances simulation faster than real time. It checks sensor format and
estimator output, not real-time throughput or the complete logistics mission.
The current native-control test and real-model application check are documented in
[the C++ guide](../docs/cpp-control.md).

## Historical diagnostics

Older environment details, web telemetry investigations and end-to-end scores are
retained in [the historical reproduction record](../docs/reproduction.md). Their
single-environment assumptions, diagnostic-only localizer descriptions,
dual-arm/stacking flows and measured scores refer to earlier versions. Use the
current run guide for source selection and mission behavior.
