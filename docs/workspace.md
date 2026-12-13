# 工作空间结构

以下路径相对仓库根目录。默认构建和测试不需要另一个 ROBOCON 项目目录。
各模块的处理过程与数据流见 [模块实现概览](modules.md)。

| 路径 | 用途 |
| --- | --- |
| `README.md` / `README.zh-CN.md` | 当前英文/中文入口 |
| `native/` | C++ 控制、pybind11 绑定和 CMake 项目 |
| `native/_deps/` | 需要保留的 pybind11、ORT API 头文件及第三方许可 |
| `native/tools/` | 控制源码的离线生成工具 |
| `native/reference/` / `native/migration_reference/` | 离线重生成与迁移对照输入，不是生产控制回退 |
| `native/build/` | 本地 CMake 构建输出，忽略 |
| `sim/` | Python 传感器、视觉、定位、配置、实体 I/O 与界面 |
| `sim/_control_native*.so` | 编译后的本地扩展，忽略 |
| `sim/assets/` | 场景 XML、网格、策略权重、YOLO 模型与来源记录 |
| `sim/assets/labels/` | 四类任务箱实际使用的 PNG 贴图 |
| `sim/web/` | 保留的旧网页前端 |
| `run_sim.sh` / `` | 默认原生窗口 / 独立抓取演示 |
| `scripts/` | 环境、构建、测试、资源和录像工具 |
| `ros2/` | 可选相机 ROS 桥与 RViz 配置 |
| `slam3d/` | 可选 CPU GLIM 桥、构建脚本、配置与补丁 |
| `tests/` | 测试；`fixtures/` 保存实际测试输入 |
| `docs/` | 指南、技术记录、规则、插图和历史 README |
| `.github/` | CI、问题模板与 PR 模板 |
| `.venv/` | 可选本地 Python 3.12 环境，忽略 |
| `build/` | 可选完整 Conda/GLIM 环境及构建产物，忽略 |
| `work/` | 本地临时记录、日志与检查报告，忽略 |

当前工作站的 `build/` 可以是指向既有共享环境的链接；它不是仓库必需输入，也不会随新克隆提供。
新增原生控制产物写入 `native/build/` 和 `sim/`。不要把编译或安装输出写进共享环境。

## 按模块查找

| 工作 | 实现与入口 |
| --- | --- |
| 步态、ONNX 策略、PD、MuJoCo 步进 | `native/robot.cpp`；`sim/robot.py` 入口 |
| 机械臂 IK/FK、限速、到位与覆盖 | `native/arms.cpp`；`sim/arms.py` 入口 |
| 规划、碰撞足迹和局部跟随 | `native/planning.cpp`；`sim/scan_planner.py` 入口 |
| 调度、观察、返程、返箱和障碍航线 | `native/mission_controller.cpp`、`mission_observe.cpp`、`mission_return*.cpp`、`mission_obstacle_tour.cpp`；`sim/mission.py` 入口 |
| 取箱、放置、计分和任务状态 | `sim/mission_python.py`；经 `sim/mission.py` 导出 |
| 最终指令选择、停车、限幅与执行顺序 | `native/runtime.cpp`；`sim/app.py` 集成 |
| RGB-D、箱心重建和关联 | `sim/perception.py` |
| YOLO OBB 推理与类别 | `sim/yolo_detector.py` |
| 箱体地标 XY 校准 | `sim/landmark_localization.py` |
| 放置区色块与校准 | `sim/zone_patch_detector.py`、`sim/place_calibration.py` |
| 箱体实体、焊接和释放接口 | `sim/cargo.py` |
| 相机、站位、容差和参数 | `sim/config.py` |
| 场景生成 | `sim/scene.py`、`sim/assets/scene.xml` |
| 相机 ROS 数据 | `sim/ros_camera.py`、`ros2/camera_bridge.py` |

## 保留的参考与资源

`sim/assets/field.xml` 是场景生成器读取的场地输入。
`sim/assets/meshes/*.obj` 是 MuJoCo 当前引用的机器人网格。
`sim/assets/labels/` 保存场景实际使用的四类箱体贴图。
`scene.mjb`、`scene.mjb.gz`、MuJoCo 日志是运行时生成文件，按忽略规则处理。
第三方来源与许可状态见 [第三方声明](../THIRD_PARTY_NOTICES.md)。
