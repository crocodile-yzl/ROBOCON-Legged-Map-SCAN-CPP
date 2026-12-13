#!/usr/bin/env bash
# Launch the ROBOCON 2027 S-Dog simulator with the native MuJoCo viewer
# (no web server). Use `python -m sim.app --port 8731` for the legacy web UI.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

"$ROOT/scripts/build_native_control.sh"
exec "$ROOT/scripts/with_project_env.sh" python -m sim.native "$@"