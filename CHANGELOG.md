# Changelog

Changes describe the current repository state. No release tag or published release
is implied.

## Unreleased

### Control and mission

- C++ extension for locomotion observations/history, ONNX inference, PD/MuJoCo
  stepping, arm control, spatial planning, task states and final command arbitration.
- Python integration retained for RGB-D/YOLO, localization, scene/cargo interfaces,
  ROS camera streaming and the viewer.
- Right-arm, single-box sequence `4 → 5 → 6 → 7 → 0 → 1 → 2 → 3`, with estimated
  navigation, post-navigation XY calibration and RGB-D floor placement calibration.
- Placement target retracts 3 cm in body X; retreat motion lasts 0.8 s, followed by
  the existing release-validation/return sequence with stationary turns.

### Verification and repository

- Selected native-control gate: 101 focused cases covering parity, planning,
  mission transitions, calibration, runtime ordering and object/array safety.
- Bounded real-model/RGB-D application check with reset; full eight-box physical
  completion and performance improvement remain unverified.
- Current bilingual entry docs, contribution guidance, license/provenance notices,
  issue/PR templates and documented build/test tooling.
- Historical README content retained under `docs/history/`.
