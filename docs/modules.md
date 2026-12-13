# 模块实现概览

本文对应当前 C++ 副本，概述各模块的主要入口、处理过程和数据流。
构建与验证范围见 [C++ 控制](cpp-control.md)，启动命令见 [运行指南](running.md)。

## 总体调用链

```mermaid
flowchart TD
    Entry[run_sim.sh / sim.native] --> App[Simulator 周期调度]
    App --> Sensors[RGB-D / 激光 / IMU]
    Sensors --> Vision[YOLO、箱心重建、放置色块]
    Sensors --> Loc[本地定位 / 可选 GLIM]
    Vision --> Align[已知地标与 XY 校准]
    Loc --> Align
    Align --> Mission[混合任务调度与状态机]
    Mission --> Plan[C++ 规划与路径跟随]
    Plan --> Cmd[vx / vy / wz]
    Mission --> Arm[C++ 机械臂控制]
    Cmd --> Runtime[C++ 指令仲裁]
    Runtime --> Arm
    Runtime --> Policy[C++ 步态策略与 PD]
    Arm --> Physics[MuJoCo 物理状态]
    Policy --> Physics
    Physics --> Sensors
    Vision --> ROS[相机 TCP 桥 / ROS 2 / RViz]
```

`vx/vy/wz` 分别表示机身前向速度、横向速度和偏航角速度。
相机检测先使用光学系：X 向右、Y 向下、Z 向前；经过固定安装外参转到机身系，再结合估计 XY/yaw 转到地图系。
正常取箱用已知地图箱心反推机器狗 XY 偏移，抓取 Z 使用固定配置；相机不重新标定机械臂高度。

## 1. 启动、场景与总调度

入口：[run_sim.sh](../run_sim.sh)、[sim/native.py](../sim/native.py)、[sim/app.py](../sim/app.py)。

启动脚本选择 Python 环境并准备扩展；`sim.native.main()` 处理参数、键盘和 MuJoCo 窗口。
`Simulator.load()` 创建一组共享的 `MjModel/MjData`，构造步态、机械臂、箱体、规划、感知、定位和任务对象。
`_tick()` 负责定位有效性、视觉刷新、控制调用、定位输出接收和遥测；`_reset_runtime()` 复位任务及传感器上下文，防止旧帧重新授权抓放。
默认窗口来自 `sim.native`，`sim.app` 还保留 HTTP/旧网页接口。

[sim/scene.py](../sim/scene.py) 的 `build()` 将 `field.xml` 场地、`sdog2.xml` 机器人、机械臂、相机、箱体、执行器和抓取约束组合成 `scene.xml`。
PNG 标签作为场景材质加载；根目录的场地 XML 是另一份参考输入，实际生成器读取 `sim/assets/field.xml`。

## 2. 原生加载与指令仲裁

入口：[sim/_native.py](../sim/_native.py)、[native/module.cpp](../native/module.cpp)、[native/runtime.cpp](../native/runtime.cpp)。

`module.cpp` 注册各控制模块，输出 `sim._control_native`。`sim/_native.py` 加载扩展，失败时提示构建；
`sim/robot.py`、`arms.py` 和 `scan_planner.py` 是兼容入口；`sim/mission.py` 汇总 Python 任务实现与 C++ 状态机。

`control_step()` 根据手动/自主模式、启动状态和定位有效性选择指令；定位失效时停车，并按阶段终止抓取、下放或返程。
已停稳的真值抓取有独立调试分支。随后限制三轴速度，先更新机械臂，再执行步态推理和物理子步，子步后采集 SLAM 传感器。
原生机械臂和规划代码通过 pybind11 使用 Python 对象及 NumPy 服务，因此运行环境仍需要 Python。

## 3. 四足步态与关节控制

入口：[native/robot.cpp](../native/robot.cpp)，核心类 `SdogPolicy`。

`observe()` 组织 47 维观测：角速度、投影重力、12 个关节的位置偏差/速度、上一动作、三轴指令和步态相位。
`infer_step()` 拼接五帧历史，通过 ONNX Runtime C API 推理 12 个关节动作，缩放后叠加站姿形成目标角度。
PD 控制将目标角度转成力矩，并根据关节转速限制可用力矩。
每个控制周期 20 ms，包含十次 2 ms 的 MuJoCo 步进；动作数组和原生对象引用有边界检查。
`pose()`、`body_velocity()`、`fallen()` 等提供仿真状态及姿态检查。

## 4. 机械臂 IK、路径与抓放

入口：[native/arms.cpp](../native/arms.cpp)，核心类 `ArmController`。

IK 把吸盘目标转换为腰转、肩、肘、腕关节角，FK 计算关节对应的吸盘位置。
`pick_body()/place_body()` 接受机身系箱心；`pick()` 接受世界系箱心，`place()` 可用传入底座位姿换算。
正常取箱由固定地图箱心和校准后的估计位姿得到机身目标，Z 使用配置中的固定高度。

控制器生成悬停、下降等路径阶段，`step()` 按关节限速推进；`carry()/retract()/stow()` 分别负责携带、回收和收臂。
`body_path_feasible()/world_path_feasible()` 检查目标和路径可达性，`is_reached()` 检查到位。
`grasp_coverage()` 检查吸盘边缘是否位于箱顶内部及接触高度，它仍是仿真几何反馈，尚未替换成压力或触觉。
自主任务只用右臂 `side=-1`；`--debug-arm-truth` 将抓取目标和底座换算切换为仿真真实 XYZ/姿态，导航与放置仍保留估计定位。

## 5. 场地图、路径规划与跟随

入口：[native/planning.cpp](../native/planning.cpp)，核心类 `SpatialMap`、`ScanPlanner`、`ScanPathFollower`。

`SpatialMap` 从场景几何建立占据和净空表示，任务再提供需要避让的箱体障碍。
`ScanPlanner.plan()` 在栅格和离散航向上搜索，结合机身足迹、杆件与线段碰撞检查，然后平滑、加密路径，输出 `PathPlan` 或失败原因。
`ScanPathFollower.command()` 按估计位姿选择前视目标，生成机身速度并在接近目标时减速，局部扫掠检查约束候选运动。
进度监测发现停滞后，由任务执行有限次数重规划；返程原地转向由独立任务阶段控制。
算法细节见 [SCAN-Planner](scan-planner.md)。

## 6. 自主任务与搬运闭环

入口：[sim/mission.py](../sim/mission.py)；Python 任务实现在 [sim/mission_python.py](../sim/mission_python.py)，C++ 调度与导航状态机位于 `native/mission_*.cpp`。

`step()` 推进子任务并检查姿态、载荷、时间与停滞；`_finish_task()` 确认结果后才推进序列。
当前顺序为 `4 → 5 → 6 → 7 → 0 → 1 → 2 → 3`，每次右臂抓一个、送一个。

| 子任务 | 主要实现 |
| --- | --- |
| `ObserveTask` | 导航至当前顺序箱观察位，等待可用类别、深度和定位 |
| `PickTask` | Python：接近、调整航向，导航结束后允许 XY 校准；满足机械臂可达范围及对应证据/停稳条件后冻结上下文，再伸臂、接触、抬升 |
| `DeliverTask` | Python：按识别类别导航到归位区，观察色块并建立放置锚点，在机械臂范围和容差内下放、释放、收臂、短时后退 |
| `ReturnToPickupTask` | 接收放置校准位姿，原地转向并返回下一箱观察位，再移交取箱流程 |
| `ReturnTask` | 序列结束或剩余时间不足时返回启动区 |
| `ObstacleTour` | C++：按障碍航线推进检查点、累计得分并处理有限重规划 |

确认当前顺序箱释放且放置锚点成功移交导航后，才增加序号并启动返程；失败会记录具体停止原因。
`RuleScoring` 和 `TaskState` 由 Python 实现。
当前使用地面放置，放置目标沿机身 X 回收 3 cm，退后由 `PLACE_RETREAT_SECONDS=0.8` 控制。
`RuleScoring` 计算仿真计分，`ObstacleTour` 保留障碍路线逻辑，不属于默认搬运主链路。

## 7. YOLO 与深度箱心重建

入口：[sim/yolo_detector.py](../sim/yolo_detector.py)、[sim/perception.py](../sim/perception.py)。

`YoloOBBDetector.predict()` 缩放/填充 RGB，以 CPU ONNX Runtime 推理四类 OBB 模型，解码类别、置信度、旋转框并进行旋转 IoU NMS，最后恢复原图坐标。
当前模型索引映射为 `0: gj → tool`、`1: sp → food`、`2: yp → medicine`、`3: yq → instrument`，
对应工具、食品、药品、仪器；配置集中在检测器的 `CLASS_NAMES/CLASS_CATEGORIES`。
`DepthBoxDetector.scan()` 渲染同帧 RGB 和轴向深度，调用 YOLO，再由 `reconstruct_cube_detections()` 提取框内深度平面及法向，
结合 200 mm 立方体尺寸尝试单面矩形或兼容双面约束，恢复相机系箱心。

同箱多个面以兼容几何中置信度最高的标签作为主类别，另一面可补充几何约束；候选按主标签置信度优先排序并去重。
几何不足时不会直接把标签中心当成箱心。
输出 `CameraDetection` 包括箱心、类别、置信度、支持点数、OBB、帧号与时间。
`PerceptionWorld.ingest()` 用估计位姿转到地图系，按 XY 距离关联记忆箱体，更新观测类别和时效；已搬走的箱子退出取货地标集合。

## 8. 定位估计与箱体 XY 校准

入口：[sim/localization.py](../sim/localization.py)、[sim/glim_bridge.py](../sim/glim_bridge.py)、[sim/landmark_localization.py](../sim/landmark_localization.py)。

本地 `GLIMLocalizer` 沿用旧类名，实际通过 `OnlineSubmapMapper` 做二维定位：速度/角速度预测、扫描匹配、关键帧子图及回环图优化。
独立三维 GLIM 由 `GLIMBridge` 子进程接收点云/IMU，返回带时间及代次的位姿，旧代次输出会被丢弃。
`auto` 优先使用有效 GLIM，否则使用本地估计；显式指定 `glim` 时要求 GLIM 有效。

`LandmarkAlignment` 用已知地图箱心和视觉测得的机身系箱心计算平移：

```text
推算机身 XY = 地图箱心 XY - R(估计 yaw) × 测得的机身系箱心 XY
XY 修正量   = 推算机身 XY - 原始估计 XY
```

yaw 和运动增量继续来自定位器，Z 使用固定名义高度。校准检查类别来源、置信度、关联歧义、帧时效及一致性。
`Simulator._refresh_visual()` 只在取箱 `calibrate/align` 阶段允许提交修正；导航期间不提交取箱校准，抓取快照建立后锁定。
定位源切换、重定位和复位会让旧证据失效。

本地预测输入目前仍由 `Simulator` 从机器人仿真速度接口取得，不能据此声称里程计完全不依赖真值。
`update(scan, gt)` 中的 `gt` 用于误差统计；相机、激光仿真也需要物理状态生成测量。

## 9. 放置色块与局部锚点

入口：[sim/zone_patch_detector.py](../sim/zone_patch_detector.py)、[sim/place_calibration.py](../sim/place_calibration.py)。

`detect_patches()` 做颜色分割、形态学处理和连通域提取，再以深度拟合平面，输出色块坐标、覆盖率、倾角、截断标志和置信度。
它识别归位区标记；任务箱类别仍由 YOLO 提供。
`detect_place_patch()` 只保留期望类别、未截断、覆盖率足够、落在观察位 ROI 与地面高度范围内的候选；多个可行候选时拒绝选定。

`PlacementAnchor.from_patch()` 用已知归位区位置反推一次 XY 锚点，之后传播定位器增量和 yaw。
任务的 `_place_base()/_start_place()` 用它换算机械臂目标，进入可放置范围后按容差结束调整。
成功后由 `PerceptionWorld.adopt_place_anchor()` 把修正移交后续导航，清理旧观测并等待新帧。

## 10. 箱体实体与抓取约束

入口：[sim/cargo.py](../sim/cargo.py)，核心类 `CargoManager`。

维护箱体 body/joint、机械臂占用、携带和投放标记。
`attach()` 在实际接触位置记录吸盘与箱体的相对平移/旋转并激活 weld 约束，不把箱子瞬移到理想位置；
`release()` 关闭约束、恢复对应碰撞状态，让物理仿真接管落箱并更新释放记录。
这些真实位姿、覆盖检查和计分属于仿真物理接口；正常视觉分类不从 `Cargo.category` 读取答案。
`--debug-known-boxes` 是显式跳过 YOLO、使用已知箱体信息辅助深度几何调试的另一个开关。

## 11. 相机显示与 ROS 桥

入口：[sim/ros_camera.py](../sim/ros_camera.py)、[ros2/camera_bridge.py](../ros2/camera_bridge.py)、[camera.rviz](../ros2/rviz/camera.rviz)。

`CameraStreamer` 经本地 TCP 发送同帧 RGB、深度、OBB 和光学系 XYZ，仅保留最新帧，防止显示端拖慢仿真。
独立 ROS Python 进程接收后发布图像、CameraInfo、点云、检测 JSON 和 Marker；桥复用仿真检测结果，不重复运行 YOLO。
TF 发布固定相机安装外参，RViz 配置负责图像、点云和检测结果显示。
`sim/minimap.py` 与 `sim/web/` 保留地图/网页显示；显示的真值统计应与控制输入区分。

## 12. 配置、构建与验证工具

[sim/config.py](../sim/config.py) 集中定义箱体/归位区地图、右臂与载荷策略、相机内外参、固定抓取高度、机械臂尺寸、站位、校准阈值和退后时长。
修改后应检查是否需要重新生成场景，并重启进程读取新配置。

| 路径 | 实现用途 |
| --- | --- |
| [build_native_control.sh](../scripts/build_native_control.sh) | 用选定解释器查找依赖并构建完整扩展 |
| [test_native_control.sh](../scripts/test_native_control.sh) | 运行选定的 101 项控制测试 |
| [check_native_control.py](../tests/check_native_control.py) | 有限周期真实 ONNX/RGB-D/估计定位/复位检查 |
| [check_repository.py](../tests/check_repository.py) | 检查仓库文件、链接、GitHub YAML、资源与忽略规则 |
| `native/tools/`、`reference/`、`migration_reference/` | 离线生成与迁移对照；生成器会覆盖相应 C++ 文件 |
| [GitHub CI](../.github/workflows/ci.yml) | 自动构建、选定测试及无窗口冒烟检查 |

现有有限周期检查不等于八箱完整物理任务验收；运行方法和已验证范围见 [C++ 控制](cpp-control.md)。
