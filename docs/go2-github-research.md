# Go2 实机移植：GitHub 资料调研

检索日期：2026-12-05。面向当前“单右臂、RGB-D/YOLO、XY 校准、导航与抓放闭环”工程。
本轮核对了仓库元数据、README，以及官方高层控制和部分社区适配源码；没有安装驱动、运行外部控制示例或连接实机。
以下“可用”表示存在相关接口或参考实现，不代表已在本项目验证兼容。

## 优先参考的仓库

| 仓库 | 已查到的内容 | 对本工程的用途与限制 |
| --- | --- | --- |
| [unitreerobotics/unitree_ros2](https://github.com/unitreerobotics/unitree_ros2) | 官方 ROS 2 消息与控制示例，README 推荐 Ubuntu 22.04 / Humble；高层 SportClient、运动状态、关节与 IMU 状态 | **底盘接入首选**。可将当前 `vx/vy/wz` 转成运动请求；官方示例本身没有标准 `cmd_vel` 订阅，需增加适配节点 |
| [unitreerobotics/unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2) | 官方 C++ SDK，支持 aarch64/x86_64；Go2 SportClient 提供 `Move`、`StopMove`、站立等方法 | 与前者是两种集成入口。可让自建 ROS 节点内部调用 SDK；不必让 SDK 和 ROS 两套控制入口同时发指令 |
| [unitreerobotics/unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python) | 官方 Python SDK，包含高层、低层、视频示例 | 适合快速读取状态和接口验证；不是当前 C++ 迁移后的必选依赖 |
| [unitreerobotics/unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco) | 官方 MuJoCo 模型与 SDK/DDS 桥，支持 Go2；README 明确当前仅支持低层开发 | 可参考 Go2 模型及底层通信。**不能假设它提供原厂高层 sport 服务**，接入后不会自动响应 `Move(vx,vy,wz)` |
| [abizovnuralem/go2_ros2_sdk](https://github.com/abizovnuralem/go2_ros2_sdk) | 非官方 ROS 2 集成；README 声称支持 AIR/PRO/EDU、WebRTC 与 CycloneDDS，包含相机/雷达、状态、建图和导航入口 | 参考传感器与标准 ROS 消息适配。版本能力是上游声明，需按实际机器、固件和连接方式核实；近期固件 WebRTC 本地连接还有认证配置要求 |
| [h-naderi/unitree-go2-slam-nav2](https://github.com/h-naderi/unitree-go2-slam-nav2) | Go2 + RTAB-Map + Nav2；含 `cmd_vel` 到 sport 请求的处理器、建图/导航启动文件 | **整合参考较直接**。README 依赖 RoboSense 雷达，另有 RealSense 入口，不应直接套到另一套雷达配置 |
| [koide3/glim_ros2](https://github.com/koide3/glim_ros2) | GLIM 的 ROS 2 包，源码订阅配置指定的 `Imu`、`PointCloud2` 等输入 | **与当前 GLIM 路线最接近**。可将现有仿真子进程数据输入改为真实 ROS 传感器；需要重做时间、外参、点字段及算法配置 |
| [realsenseai/realsense-ros](https://github.com/realsenseai/realsense-ros) | RealSense ROS 驱动，含 RGB、深度、CameraInfo、对齐深度、点云和 IMU 配置 | 选用 RealSense 时作为 RGB-D 输入基础；需核对型号、librealsense 与 ROS 分支版本。原 IntelRealSense 地址已重定向至该组织 |
| [botbotrobotics/BotBrain](https://github.com/botbotrobotics/BotBrain) | ROS 2 Humble 整机系统，README 列出 Go2/Go2-W、Jetson、D435i、RTAB-Map、Nav2 和安装结构 | 参考传感器安装、供电、部署和整机节点组织；系统范围较大，本工程可选择性借鉴 |

## 机械臂相关资料

| 仓库 | 参考价值 | 当前限制 |
| --- | --- | --- |
| [kaolab-research/d1_arm_control](https://github.com/kaolab-research/d1_arm_control) | D1 机械臂笛卡尔/IK 控制探索。源码通过 SDK DDS 向 `rt/arm_Command` 发布关节命令，并连接 IK 服务 | 体量小、缺少 README，不是完整 ROS 2 驱动；仅在实际选择 D1 时继续评估，不能直接替代本项目四关节臂控制 |
| [wxyanxw/Go2-EDU-Mycobot-320-M5-Gazebo-Simulation-with-Navigation-and-MoveIt](https://github.com/wxyanxw/Go2-EDU-Mycobot-320-M5-Gazebo-Simulation-with-Navigation-and-MoveIt) | Go2 EDU 搭载 Mycobot 320 M5，含模型、导航与 MoveIt 集成思路 | README 使用 **ROS 1 Noetic / move_base / Gazebo**，主要是仿真参考，不是现成 ROS 2 实机搬运方案 |

目前没有确认到能直接匹配“本项目四关节单右臂 + 真空吸盘 + 四类任务箱闭环”的完整 Go2 仓库。
机械臂驱动、运动学参数及压力反馈方案仍取决于最终硬件，现有四关节 IK 不能直接套用到 D1 或 Mycobot。

## 官方接口：可直接对应当前速度输出

官方 SDK2 的 [sport_client.hpp](https://github.com/unitreerobotics/unitree_sdk2/blob/b7fec6020eb93d4c059a6edf19905e12a75a8d3d/include/unitree/robot/go2/sport/sport_client.hpp)
声明 `Move(float vx, float vy, float vyaw)` 和 `StopMove()`。
官方 ROS 2 的 [ros2_sport_client.cpp](https://github.com/unitreerobotics/unitree_ros2/blob/668d1ec5a05d1c38d3306bdca7d59f2ba3581a88/example/src/src/common/ros2_sport_client.cpp#L47)
将三轴速度写成请求参数 `x/y/z`，再发布给机器人内置的运动服务。

| 当前工程数据 | 建议的 ROS 接口 | Go2 侧对应 |
| --- | --- | --- |
| 规划器输出 `vx/vy/wz` | 自建节点接收 `geometry_msgs/Twist` | `SportClient.Move()`；Move API ID 为 1008 |
| 正常停车、指令超时 | 适配层显式停车逻辑 | `SportClient.StopMove()`；API ID 为 1003 |
| 底盘运动状态 | 读取后转换为本工程底盘状态/里程计接口 | `sportmodestate` 或 `lf/sportmodestate`，类型 `unitree_go/SportModeState` |
| IMU、关节状态 | 转换为 `sensor_msgs/Imu`、`JointState` 等 | `unitree_go/LowState` 内含 `imu_state` 和电机状态；具体话题以机器实测为准 |
| 相机测量 | 同步 RGB、对齐深度、CameraInfo | 使用实际 RGB-D 驱动；已查到的 Go2 前置视频入口不足以证明它提供对齐深度 |

ROS 2 请求话题为 `/api/sport/request`，使用 `unitree_api/Request`，
见 [ros2_sport_client.h](https://github.com/unitreerobotics/unitree_ros2/blob/668d1ec5a05d1c38d3306bdca7d59f2ba3581a88/example/src/include/common/ros2_sport_client.h#L72)。
高层服务运行在机器人侧，官方 ROS 仓库提供客户端示例；它与向 `/lowcmd` 发布关节目标是两条不同控制路线。

运动状态消息含位置、速度、yaw_speed、机身高度及 IMU，见
[SportModeState.msg](https://github.com/unitreerobotics/unitree_ros2/blob/668d1ec5a05d1c38d3306bdca7d59f2ba3581a88/cyclonedds_ws/src/unitree/unitree_go/msg/SportModeState.msg)。
这些字段不应直接当成无漂移的地图定位，还需确认坐标、时基并接入 SLAM/定位。
机器人版本、固件及 SDK 控制可用性尚未提供，本轮不能确认具体机器的权限与功能范围。

## 社区源码中需要保留判断的地方

1. **超时停车不宜原样复制。** h-naderi 的
   [sport_ctrl.py](https://github.com/h-naderi/unitree-go2-slam-nav2/blob/34ba48bbaf4adf99532b650c35e3ab713887c9ea/go2_cmd_processor/go2_cmd_processor/sport_ctrl.py#L86)
   有默认 0.25 秒超时，但超时后发布 API ID 0。官方 `StopMove()` 使用 1003，尚无证据证明两者等价。
   可借鉴其 `Twist → sport` 映射，停车应按官方接口单独实现和验证。
2. **全零速度可能在中间层被跳过。** abizovnuralem 的
   [robot_control_service.py](https://github.com/abizovnuralem/go2_ros2_sdk/blob/b440609591a249e7bdd4bbc88e056a3660575447/go2_robot_sdk/go2_robot_sdk/application/services/robot_control_service.py#L22)
   在 `handle_cmd_vel()` 中仅非零时调用发送方法。这个局部事实不能证明整套系统没有其他停车措施，
   但本工程接入时必须核对完整零速、超时和停止链路。其
   [driver node](https://github.com/abizovnuralem/go2_ros2_sdk/blob/b440609591a249e7bdd4bbc88e056a3660575447/go2_robot_sdk/go2_robot_sdk/presentation/go2_driver_node.py#L206)
   订阅的是 `cmd_vel_out`，不能忽略 mux/话题重映射。
3. **ROS 1 与 ROS 2 示例分开使用。** Mycobot 项目的 MoveIt/导航结构可参考，Noetic 启动和包不能直接放进 Humble 工作空间。
4. **MuJoCo 接口一致不等于高层服务一致。** 官方模拟器适合低层策略和关节控制验证；若先用厂家高层步态，应给本工程另做高层速度仿真适配。

## 与当前工程的对应改造点

| 当前模块 | 后续实机适配 |
| --- | --- |
| `native/robot.cpp` | 第一阶段用 Go2 高层速度接口替代当前 S-Dog 步态/PD/物理步进；不直接迁移这份策略到 Go2 电机 |
| `sim/app.py`、`native/runtime.cpp` | 拆出 MuJoCo 状态与物理循环；ROS 定时器读取硬件状态，仲裁任务指令并发送到底盘 |
| `sim/perception.py`、`yolo_detector.py` | 保留 YOLO 和纯 RGB-D 几何算法；用真实同步图像和 CameraInfo 替代 MuJoCo 渲染器，接入实测外参 |
| `sim/glim_bridge.py`、`localization.py` | 参考 `glim_ros2` 接入真实点云/IMU；底盘预测输入改成真实测量，不再读仿真速度 |
| `landmark_localization.py`、`place_calibration.py` | 保留已知箱心/色块反推 XY 的计算；通过统一位姿接口传递修正，避免和 SLAM 同时发布冲突的 TF |
| `native/planning.cpp` | 从场景几何地图改为实际地图/障碍输入；Nav2 项目作为另一种导航后端参考，不必第一步替换已有规划器 |
| `native/mission.cpp` | 保留取箱、投放和返回流程；替换对仿真实体的直接访问，成功条件使用真实驱动与传感器反馈 |
| `native/arms.cpp`、`sim/cargo.py` | 以实际机械臂驱动替代 MuJoCo 执行器与 weld；重新标定运动学，并以压力/关节反馈判断抓取、携带和释放 |

建议先建立一个最小 ROS 2 Go2 底盘适配包：输入速度指令，输出底盘状态，提供明确的停止行为。
再连接真实相机和定位，复用现有 XY 校准，最后接机械臂完成首箱任务。
若选 Humble，当前 Python 3.12 仿真环境与常见 Ubuntu 22.04 ROS Python 3.10 环境应隔离；
优先使用 C++ ROS 节点/进程通信，现有 pybind 扩展若需在 ROS Python 中加载，应为对应解释器重新构建。

## 来源状态与调研边界

本轮官方 `unitree_sdk2`、`unitree_ros2`、`unitree_sdk2_python`、`unitree_mujoco` 的 GitHub 元数据均标记 BSD-3-Clause；
RealSense 为 Apache-2.0，BotBrain 为 MIT。社区项目可能存在 README、根许可及单文件声明差异，
例如 Go2/Mycobot 的 README 宣称 MIT，但 GitHub 识别的许可为 Apache-2.0；正式复制代码时需逐文件核对。
h-naderi、D1 及 GLIM ROS 包的 API 元数据未识别出 SPDX 许可，不能据此推断没有授权或可以任意复用。

部分 GitHub 搜索请求触发匿名搜索限流，随后通过已找到的仓库链接、官方组织仓库及源码进行核对；这不是全站穷尽检索。
没有确认实机 Go2 型号、固件、雷达/相机及机械臂，因此暂不决定硬件驱动与软件版本锁定。
本轮结论是选型资料和源码核对结果，未进行依赖安装、编译或实机兼容性验收。
