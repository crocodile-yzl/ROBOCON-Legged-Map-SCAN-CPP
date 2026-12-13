# Third-party notices and asset provenance

This inventory records the components currently present or used by the project.
It is not a project-wide license grant. See [LICENSE](LICENSE). Preserve original
component notices when distributing material covered by them. Installed packages
also carry their own transitive dependencies and license files.

## Retained component licenses

| Component | Location / provenance | Retained license |
| --- | --- | --- |
| pybind11 3.0.2 headers and build files | `native/_deps/pybind11-wheel/`; wheel origin and SHA-256 in [dependency inventory](native/_deps/README.md) | [BSD-style license](native/_deps/pybind11-wheel/pybind11-3.0.2.dist-info/licenses/LICENSE) |
| ONNX Runtime C API 22 headers (package 1.22.0) | `native/_deps/ort/include/`; NuGet package/header hashes in dependency inventory | [MIT license](native/_deps/licenses/onnxruntime-LICENSE) |
| YOLO OBB decoding/NMS adaptation | `sim/yolo_detector.py`; upstream ROS C++ files recorded in [perception notes](docs/yolo-perception.md) and model provenance | [MIT notice](docs/yolo-license.txt), Alejandro González Cantón and Miguel Ángel González Santamarta |

The ONNX Runtime runtime library is supplied by the selected Python environment;
the bundled header package is not the runtime. MuJoCo headers/library come from
the installed MuJoCo wheel. Their respective package notices remain applicable.

## Runtime and optional tools

MuJoCo, ONNX Runtime, NumPy, SciPy, Pillow and the packages in the requirements files
are installed dependencies. Their licenses are supplied by their distributions;
this repository does not replace those licenses. Optional GLIM and its dependencies
are fetched/built by `scripts/setup_env.sh` and `slam3d/`; retain the licenses supplied
with those source/build distributions. Optional ROS 2/RViz belongs to the separate
ROS installation. Legacy web assets fetched by `scripts/vendor_web_assets.sh`
include Three.js and MuJoCo WASM; retain their distributed license notices as well.

## Models and simulation assets

| Material | Current record | Permission status |
| --- | --- | --- |
| Four-class YOLO OBB model | `sim/assets/task_boxes_obb.onnx`; [provenance JSON](sim/assets/task_boxes_obb.provenance.json) records source checkpoint hash, exported ONNX hash, Ultralytics version/settings and class mapping | No blanket redistribution/license claim is made for the checkpoint, export or training data. Upstream training/export tool terms must be checked separately; the adapter's MIT notice does not license the weights. |
| Locomotion policy | `sim/assets/sdog_supermimic_flat.onnx` | Runtime input; a separate license/provenance grant has not been established here. |
| Robot model and meshes | `sim/assets/sdog2.xml`, `sim/assets/meshes/*.obj` | Runtime inputs; original rights and provenance must be confirmed before redistribution requiring permission. |
| Active box label PNGs | `sim/assets/labels/`; the [label guide](docs/box-label-guide.md) records verbatim copying from `/home/y/ROBOCON-Go2-Map/sim/assets/labels/` | This copy origin is recorded; an earlier creator/source or general reuse permission has not been established here. No rule-book derivation is inferred. |
| Rule book | [ROBOCON 2027 rules V2.0](docs/rules/2027年足式机器人挑战赛-V2.0.pdf) | Competition-source reference material; not relicensed by this repository. |
| Field XML, terrain textures, documentation images/animations | `sim/assets/field.xml`, terrain and `docs/media/` files | Preserved source/reference assets; no inferred blanket license. |

Absolute training-machine/source paths in provenance files are historical origin
records, not required checkout locations. Their presence is not evidence of a
license grant. Resolve unclear rights with the relevant owners before publishing
or redistributing affected material.
