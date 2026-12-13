#!/usr/bin/env bash
# The maintained native-control gate. Full discovery also includes historical
# integration fixtures documented in docs/cpp-control.md.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export MUJOCO_GL="${MUJOCO_GL:-egl}"
export PYTHONPATH="$ROOT/tests:$ROOT${PYTHONPATH:+:$PYTHONPATH}"
exec "$ROOT/scripts/with_project_env.sh" python -m unittest \
  test_native_motion_parity test_cpp_arm_planning test_bar_inflation \
  test_native_mission_parity test_return_turn test_return_observation_handoff \
  test_landmark_localization test_native_runtime test_native_robot_safety "$@"
