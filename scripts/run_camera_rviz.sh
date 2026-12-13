#!/usr/bin/env bash
# RViz front end for the simulator's depth camera.
#
#   ./scripts/run_camera_rviz.sh                 # bridge + RViz (sim already running)
#   ./scripts/run_camera_rviz.sh --with-sim      # also start ./run_sim.sh --ros-camera
#   ./scripts/run_camera_rviz.sh --bridge-only   # no GUI, publish topics only
#   ./scripts/run_camera_rviz.sh --with-sim -- --mode manual
#
# The simulator must be started with --ros-camera so it opens the frame link.
# ROS 2 distro and Python are detected automatically. Override them when the
# host has more than one ROS installation:
#   ROBOCON_ROS_SETUP=/opt/ros/jazzy/setup.bash
#   ROBOCON_ROS_PYTHON=/usr/bin/python3
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
PORT=8765
WITH_SIM=0
BRIDGE_ONLY=0
RVIZ_ONLY=0
SIM_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --port) PORT="$2"; shift 2 ;;
    --with-sim) WITH_SIM=1; shift ;;
    --bridge-only) BRIDGE_ONLY=1; shift ;;
    --rviz-only) RVIZ_ONLY=1; shift ;;
    --) shift; SIM_ARGS=("$@"); break ;;
    -h|--help) sed -n '2,10p' "${BASH_SOURCE[0]}"; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done
if [[ "$BRIDGE_ONLY" -eq 1 && "$RVIZ_ONLY" -eq 1 ]]; then
  echo "[rviz] --bridge-only and --rviz-only are mutually exclusive" >&2
  exit 2
fi
if [[ ${#SIM_ARGS[@]} -gt 0 && "$WITH_SIM" -ne 1 ]]; then
  echo "[rviz] simulator arguments after -- require --with-sim" >&2
  exit 2
fi
if [[ "$WITH_SIM" -eq 1 || "$BRIDGE_ONLY" -eq 0 ]]; then
  if [[ -z "${DISPLAY:-}" ]]; then
    if [[ -S /tmp/.X11-unix/X1 ]]; then export DISPLAY=:1
    elif [[ -S /tmp/.X11-unix/X0 ]]; then export DISPLAY=:0
    else echo "[rviz] no display found; set DISPLAY or use --bridge-only" >&2; exit 1
    fi
  fi
  if command -v xdpyinfo >/dev/null && ! xdpyinfo -display "$DISPLAY" >/dev/null 2>&1; then
    echo "[rviz] cannot open DISPLAY=$DISPLAY" >&2; exit 1
  fi
  echo "[rviz] DISPLAY=$DISPLAY"
fi

ROS_SETUP="${ROBOCON_ROS_SETUP:-}"
if [[ -z "$ROS_SETUP" ]]; then
  for candidate in /opt/ros/jazzy/setup.bash /opt/ros/humble/setup.bash; do
    if [[ -f "$candidate" ]]; then
      ROS_SETUP="$candidate"
      break
    fi
  done
fi
if [[ -z "$ROS_SETUP" || ! -f "$ROS_SETUP" ]]; then
  echo "[rviz] ROS 2 setup.bash not found (tried Jazzy and Humble); set ROBOCON_ROS_SETUP" >&2
  exit 1
fi
# ROS setup scripts reference unset variables; they are not `set -u` safe.
set +u
# shellcheck disable=SC1091
source "$ROS_SETUP"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

ROS_PYTHON="${ROBOCON_ROS_PYTHON:-}"
if [[ -z "$ROS_PYTHON" ]]; then
  for candidate in /usr/bin/python3 /usr/bin/python3.12 /usr/bin/python3.10; do
    if [[ -x "$candidate" ]] && "$candidate" -c "import rclpy, numpy, PIL, visualization_msgs" >/dev/null 2>&1; then
      ROS_PYTHON="$candidate"
      break
    fi
  done
fi
if [[ -z "$ROS_PYTHON" ]] || ! "$ROS_PYTHON" -c "import rclpy, numpy, PIL, visualization_msgs" >/dev/null 2>&1; then
  echo "[rviz] ROS Python needs rclpy, numpy, Pillow and visualization_msgs; set ROBOCON_ROS_PYTHON" >&2
  exit 1
fi
echo "[rviz] ROS distro=${ROS_DISTRO:-unknown} setup=$ROS_SETUP python=$ROS_PYTHON"

SIM_PID=""
BRIDGE_PID=""
RVIZ_PID=""
cleanup() {
  [[ -n "$RVIZ_PID" ]] && kill "$RVIZ_PID" 2>/dev/null || true
  [[ -n "$BRIDGE_PID" ]] && kill "$BRIDGE_PID" 2>/dev/null || true
  [[ -n "$SIM_PID" ]] && kill "$SIM_PID" 2>/dev/null || true
  wait 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if [[ "$WITH_SIM" -eq 1 ]]; then
  # A cold native build can exceed the camera startup budget. Finish it
  # synchronously before starting the process whose camera is awaited.
  "$ROOT/scripts/build_native_control.sh"
  ( cd "$ROOT" && exec env -u MUJOCO_GL ./run_sim.sh --ros-camera --ros-camera-port "$PORT" "${SIM_ARGS[@]}" ) &
  SIM_PID=$!
  echo "[rviz] simulator started (pid $SIM_PID); waiting for the camera link…"
  READY=0
  for ((attempt=0;attempt<60;attempt++)); do
    if ! kill -0 "$SIM_PID" 2>/dev/null; then
      echo "[rviz] simulator exited before opening camera link" >&2; exit 1
    fi
    if (exec 3<>"/dev/tcp/127.0.0.1/$PORT") 2>/dev/null; then READY=1; break; fi
    sleep 0.5
  done
  if [[ "$READY" -ne 1 ]]; then echo "[rviz] camera link timed out" >&2; exit 1; fi
fi

if [[ "$RVIZ_ONLY" -eq 0 ]]; then
  "$ROS_PYTHON" "$ROOT/ros2/camera_bridge.py" --port "$PORT" &
  BRIDGE_PID=$!
  sleep 1.0
  if ! kill -0 "$BRIDGE_PID" 2>/dev/null; then
    echo "[rviz] camera bridge exited during startup" >&2; exit 1
  fi
fi

if [[ "$BRIDGE_ONLY" -eq 1 ]]; then
  echo "[rviz] bridge only; topics under /camera. Ctrl-C to stop."
  wait "$BRIDGE_PID"
else
  rviz2 -d "$ROOT/ros2/rviz/camera.rviz" &
  RVIZ_PID=$!
  PIDS=("$RVIZ_PID")
  [[ -n "$BRIDGE_PID" ]] && PIDS+=("$BRIDGE_PID")
  [[ -n "$SIM_PID" ]] && PIDS+=("$SIM_PID")
  wait -n "${PIDS[@]}"
fi
