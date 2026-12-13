---
name: Bug report / 问题反馈
about: Reproduce a build, simulation, navigation, grasp, placement or vision issue
labels: ''
assignees: ''
---

## Expected and observed / 预期与实际

Describe the task state and what differs. For a mission stop, include the last
`[mission …]` lines and box ID.

## Reproduction / 复现

- Commit or local changes:
- Exact build/launch command:
- Mode and navigation source:
- `--debug-arm-truth` enabled? `--debug-known-boxes` enabled?
- Steps from reset:

## Environment / 环境

- Linux distribution / architecture:
- Python interpreter and version:
- MuJoCo / ONNX Runtime versions:
- ROS/GLIM used, if any:

## Evidence / 证据

Attach relevant terminal output, camera/detection screenshot or depth context.
For a build failure include the first compiler/error message, not only the final
exit code. Redact private data as needed.
