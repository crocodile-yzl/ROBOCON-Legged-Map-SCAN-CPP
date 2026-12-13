#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -n "${ROBOCON_CONTROL_PYTHON:-}" ]]; then
  PYTHON="$ROBOCON_CONTROL_PYTHON"
elif [[ -n "${ROBOCON_ENV_PREFIX:-}" ]]; then
  ENV_PREFIX="$ROBOCON_ENV_PREFIX"
  [[ "$ENV_PREFIX" == /* ]] || ENV_PREFIX="$ROOT/$ENV_PREFIX"
  PYTHON="$ENV_PREFIX/bin/python"
else
  PYTHON="$ROOT/build/robocon-env/bin/python"
fi
if ! command -v "$PYTHON" >/dev/null 2>&1; then
  printf 'Python not found: %s\nSet ROBOCON_CONTROL_PYTHON to a Python 3.12 interpreter with requirements-native.txt installed.\n' "$PYTHON" >&2
  exit 1
fi
PYTHON="$("$PYTHON" -c 'import sys; print(sys.executable)')"
cmake -S "$ROOT/native" -B "$ROOT/native/build" -DPython_EXECUTABLE="$PYTHON" -DCMAKE_BUILD_TYPE=Release -DCONTROL_PARTIAL_BUILD=OFF "$@"
cmake --build "$ROOT/native/build" --parallel "${ROBOCON_BUILD_JOBS:-2}"
