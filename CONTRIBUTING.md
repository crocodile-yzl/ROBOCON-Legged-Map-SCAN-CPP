# Contributing

This project currently supports Linux x86-64 and Python 3.12. Start with the
[README](README.md) and [C++ control guide](docs/cpp-control.md). Optional ROS/GLIM
setup is separate from the minimum simulation build.

## Make a change

1. Create a branch for one focused change. Keep generated output and local logs out
   of the patch; retain required meshes, models and third-party notices.
2. Identify the implementation boundary. C++ in `native/` owns control decisions;
   Python in `sim/` supplies perception, localization, scene I/O and UI services.
   The thin `sim/robot.py`, `arms.py`, `scan_planner.py` and `mission.py` interfaces
   are not independent Python control implementations.
3. For generated C++ sources, keep the corresponding generator/reference input in
   sync if regeneration is expected. `native/tools/` may overwrite those sources.
4. Rebuild and run the relevant checks below. Explain observed behavior and limits
   in the PR, including commands you did not run.

```bash
export ROBOCON_CONTROL_PYTHON="$PWD/.venv/bin/python"
./scripts/build_native_control.sh
./scripts/test_native_control.sh
./scripts/with_project_env.sh python tests/check_native_control.py
```

The test launcher runs the selected 101-case native-control gate, not every
historical test. The application check is bounded and headless, using actual
models/RGB-D; passing it does not demonstrate an entire eight-box mission.
Add focused behavioral tests when changing control or safety boundaries. Docs-only
changes need link/command review rather than a new control test.

## Preserve the current mission contract

Right arm only, one box per trip; order `4 → 5 → 6 → 7 → 0 → 1 → 2 → 3`.
Navigation uses an estimated pose; camera calibration corrects XY after navigation.
Keep freshness, context, collision, IK, support, attachment and release gates.
A timeout must not become a successful grasp or delivery. Ground placement is the
current validation scope; the dormant scene left arm does not imply dual-arm missions.
Treat truth/debug flags explicitly in tests and reports.

## Report a problem or submit a PR

Use the issue templates with the exact launch/build command, interpreter and OS,
expected/observed result, task state, relevant `[mission …]` logs, and debug flags.
For vision issues include the image/depth context when available. Describe simulator
changes separately from real-hardware expectations; this repository's checks are
simulation checks. Redact private paths or data where appropriate.

Do not add model weights, rule-book extracts or other third-party assets without
recording their source, checksum and permission status. See [LICENSE](LICENSE) and
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md): no project-wide open-source grant
has been established, and this guide does not introduce a contributor license grant.
