Local build dependencies (no install into shared build/robocon-env):

- pybind11 3.0.2 wheel from https://pypi.org/project/pybind11/3.0.2/,
  extracted into pybind11-wheel; its BSD license is in
  pybind11-wheel/pybind11-3.0.2.dist-info/licenses/LICENSE.
  Wheel SHA256: f8a6500548919cc33bcd220d5f984688326f574fa97f1107f2f4fdb4c6fb019f.
- ONNX Runtime C API22 header and MIT license extracted from official
  https://www.nuget.org/api/v2/package/Microsoft.ML.OnnxRuntime/1.22.0.
  Package SHA256: d571e63a2329baacb713f441e65ad75284de354db6e1ac435fe4bebbb417986a.
  Header SHA256: ed5c8a336708866d21e0c3f5374229e6753088046fcbf69f81394fcbfd730609.
  Only the headers and license are needed. The downloaded package is not used at runtime.

Native inference dynamically loads the existing project ONNX Runtime1.32.0
library and explicitly requests stable API22 via OrtGetApiBase()->GetApi(22).
An unsupported API is rejected. Inference never calls the Python ORT wrapper.
The runtime version is exposed as SdogPolicy.runtime_version.

MuJoCo headers and library come from the existing read-only project wheel3.17.0.
The native extension checks mj_version()==mjVERSION_HEADER before using pointers.
Model and data objects are retained for the driver's lifetime. CMake records the
library paths and RPATH. To use another interpreter, configure
ROBOCON_CONTROL_PYTHON and rebuild; the shared Python environment is not modified.

Rebuild from the project root: ./scripts/build_native_control.sh.
Build products remain in native/build and sim/_control_native*.so.
