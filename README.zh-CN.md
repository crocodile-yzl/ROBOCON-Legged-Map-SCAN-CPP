# ROBOCON 2027 足式机器人仿真器 — C++ 控制

[English](README.md) · **简体中文**

[文档索引](docs/README.md) · [启动与调试](docs/running.md) · [模块实现概览](docs/modules.md)

> 本项目是 `ROBOCON-Legged-Map-SCAN` 的控制迁移副本。步态、机械臂、空间规划、任务调度、部分任务状态机和运行时指令仲裁在 C++ 扩展中执行；取箱、放置、计分与任务状态数据，以及 RGB-D/YOLO、定位服务、MuJoCo 场景、遥测和 viewer 由 Python 提供。当前自动任务使用右臂单箱搬运流程，已通过维护中的控制测试和有限步数应用检查，八箱连续搬运和实机运行尚未验收。

## 项目简介

本项目在 MuJoCo 中模拟 ROBOCON 2027 足式机器人场地。机器人使用学习型四足运动策略、四关节真空吸盘机械臂和前置 RGB-D 相机；导航使用 SCAN-Planner，定位可使用本地估计或可选的 CPU GLIM 链路。默认入口是 MuJoCo 原生 viewer，不启动网页服务。

![任务过程](docs/media/mission.gif)

| 项目 | 当前配置 |
| --- | --- |
| 控制与物理 | 控制周期 50 Hz；物理步进 500 Hz；MuJoCo implicit-fast |
| 四足运动 | S-Dog SuperMimic ONNX 策略；47 维观测、5 帧历史 |
| 机械臂 | 左右各 4 自由度；位置执行器与真空吸盘；自动任务只用右臂 |
| 感知 | 640×360 RGB-D、YOLO OBB 四类箱体模型，配置频率 5 Hz |
| 定位 | 本地定位估计；可选 16 线激光、500 Hz IMU 输入的 CPU GLIM |
| 导航 | SCAN-Planner：三维占据、偏航相关足迹、全局搜索和局部路径跟随 |
| 自动搬运 | 右臂一次一箱，顺序 `4 → 5 → 6 → 7 → 0 → 1 → 2 → 3`；当前为地面放置流程 |

## 1. 相关工作

本 README 的“快速开始、依赖、标准编译、运行、可选配置、验证和许可”组织方式编排
## 2. 依赖要求

### 2.1 基础系统

当前开发和验证基线为 Ubuntu 24.04 / Linux x86-64。需要：

- Python 3.12、`python3.12-venv`、`python3.12-dev`；
- CMake ≥ 3.18、GNU C++17 编译器、`make`；
- MuJoCo 原生窗口所需的桌面显示和 OpenGL/EGL 运行库；
- `git`、`pkg-config`；
- 不需要 CUDA 或 NVIDIA 驱动，控制扩展和默认推理使用 CPU。

在 Ubuntu 上可以先安装系统工具：

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake git pkg-config \
  python3.12 python3.12-venv python3.12-dev \
  libgl1 libegl1 libglfw3
```

如果发行版没有 `python3.12` 软件包，请使用系统包管理器安装 Python 3.12，或将已有的 Python 3.12 路径传给 `ROBOCON_CONTROL_PYTHON`。不要用 Python 3.10/3.11 的环境编译后再切换解释器。

### 2.2 Python 运行环境

`requirements-native.txt` 固定当前 C++ 控制和仿真的 Python 依赖：

| 包 | 版本 |
| --- | --- |
| MuJoCo | 3.17.0 |
| ONNX Runtime | 1.32.0 |
| NumPy | 2.5.5 |
| SciPy | 1.18.1 |
| Pillow | 11.3.0 |
| imageio-ffmpeg | 0.8.2 |

仓库已保留 pybind11 和 ONNX Runtime API 头文件；CMake 会从当前 Python 环境定位 MuJoCo 和 ONNX Runtime 动态库。控制扩展仍通过 pybind11 调用 Python 提供的场景、感知和定位对象。

### 2.3 可选 ROS 2 与 RViz

仿真和 C++ 控制本身不依赖 ROS。只有需要将仿真相机画面显示到 RViz 时，才需要 ROS 2 Humble 或 Jazzy、`rviz2`、`rclpy`、`visualization_msgs` 和 Pillow。`scripts/run_camera_rviz.sh` 会自动选择 `/opt/ros/jazzy` 或 `/opt/ros/humble`，也可以通过 `ROBOCON_ROS_SETUP` 和 `ROBOCON_ROS_PYTHON` 明确指定；ROS 环境与项目 Python venv 分开运行。

### 2.4 可选 GLIM

GLIM 是可选的 CPU 三维激光惯性定位链。没有 GLIM 时，`--nav-source auto` 会退回本地定位估计；需要完整链路时按[环境复现文档](docs/reproduction.md)安装 Miniforge/Miniconda，并构建仓库提供的 CPU GLIM 桥。ROS 2/RViz 和 GLIM 是两套独立的可选组件。

## 3. 三分钟快速开始

### 第一步：获取项目

先获取 `ROBOCON-Legged-Map-SCAN-CPP` 副本，然后从仓库根目录执行后续命令：

```bash
cd ROBOCON-Legged-Map-SCAN-CPP
```

### 第二步：创建 Python venv

```bash
python3.12 -m venv .venv
./.venv/bin/python -m pip install --upgrade pip
./.venv/bin/python -m pip install -r requirements-native.txt
export ROBOCON_CONTROL_PYTHON="$PWD/.venv/bin/python"
```

`ROBOCON_CONTROL_PYTHON` 只对当前终端有效。每次打开新终端都要重新设置，或者先执行：

```bash
source .venv/bin/activate
export ROBOCON_CONTROL_PYTHON="$PWD/.venv/bin/python"
```

### 第三步：编译 C++ 控制扩展

```bash
./scripts/build_native_control.sh
```

脚本会调用 CMake，将机器人、机械臂、规划、C++ 任务状态机和运行时模块编译为 `sim._control_native`。取箱、放置、计分及任务状态仍由 Python 实现。修改 C++、MuJoCo 或 ONNX Runtime 后都要重新执行这一步。

### 第四步：启动仿真

```bash
./run_sim.sh --debug-arm-truth --nav-source auto --autostart
```

这是当前抓取调试命令：导航仍使用估计位姿，导航后的 XY 校准仍保留；仅机械臂抓取目标和机身换算使用仿真真值。正常 YOLO 识别时不要添加 `--debug-known-boxes`，该开关会跳过 YOLO 并读取已知箱体信息。

首次只想检查场景和相机画面时，去掉 `--autostart`，在 MuJoCo 窗口按**空格**启动任务。`--nav-source auto` 优先使用可用 GLIM，否则使用本地定位估计；按 **R** 复位，按 **Q** 或 **Esc** 退出。

## 4. 标准编译与启动

### 4.1 默认任务赛

```bash
# 窗口打开后自动启动
./run_sim.sh --nav-source auto --autostart
```

### 4.2 当前抓取调试模式

```bash
./run_sim.sh --debug-arm-truth --nav-source auto --autostart
```

### 4.3 手动模式

```bash
./run_sim.sh --mode manual --nav-source auto
```

手动模式使用 `W/A/S/D` 平移、`J/L` 原地偏航；`SPACE` 停车，`P` 暂停。任务模式和手动模式可用 `1/2` 切换。

### 4.4 相机与 RViz：两个终端

安装 ROS 2 Humble 或 Jazzy 后，推荐用脚本同时启动仿真、相机桥和 RViz：

```bash
./scripts/run_camera_rviz.sh --with-sim -- \
  --debug-arm-truth --nav-source auto --autostart
```

若希望像 EGO-Planner 的“先打开可视化、再启动仿真”方式分两个终端：

```bash
# 终端 1：先启动 RViz 和相机桥；等待它们打开
./scripts/run_camera_rviz.sh

# 终端 2：启动带 ROS 相机输出的仿真
./run_sim.sh --ros-camera --debug-arm-truth --nav-source auto --autostart
```

仿真已经启动时，第二个终端只运行 `./scripts/run_camera_rviz.sh`；仿真必须在启动时带 `--ros-camera`。默认 TCP 端口为 `8765`，ROS domain 为 `42`，RViz 配置为 `ros2/rviz/camera.rviz`。端口不一致时同时修改：

```bash
./run_sim.sh --ros-camera --ros-camera-port 8766 --nav-source auto
./scripts/run_camera_rviz.sh --port 8766
```

#### ROS 2 Jazzy Docker

已在 Ubuntu 24.04 / ROS 2 Jazzy 容器中验证相机桥和 RViz。推荐让 MuJoCo 仿真继续运行在宿主机，Jazzy 容器只负责 ROS 2 相机桥和 RViz。

宿主机终端 1：

```bash
cd ~/ROBOCON-Legged-Map-SCAN-CPP
./run_sim.sh --ros-camera --debug-arm-truth --nav-source auto --autostart
```

宿主机终端 2：

```bash
docker start ros2-jazzy-docker-ros2-1

# 允许容器中的 root 进程访问宿主机 X11；宿主机图形会话重启后可能需要重新执行
xhost +SI:localuser:root

docker exec -it ros2-jazzy-docker-ros2-1 bash
```

容器内：

```bash
cd /workspace/ROBOCON-Legged-Map-SCAN-CPP
source /opt/ros/jazzy/setup.bash
./scripts/run_camera_rviz.sh
```

如果脚本报 `cannot open DISPLAY=:1`，先在宿主机执行 `xhost +SI:localuser:root`，再在容器内确认 X11：

```bash
xdpyinfo -display "$DISPLAY" >/dev/null && echo "X11 OK"
```

当前测试容器挂载了 `/tmp/.X11-unix`，并设置了 `DISPLAY=:1`。如果桌面会话使用其他 DISPLAY，以宿主机的 `echo $DISPLAY` 为准。容器还需要能够访问宿主机仿真的 TCP 相机端口 `8765`；使用 host 网络最直接。


默认话题包括：

| 内容 | 话题 |
| --- | --- |
| YOLO 旋转框和类别 | `/camera/yolo/image` |
| 原始 RGB | `/camera/color/image_raw` |
| 深度预览 | `/camera/depth/colorized` |
| 深度点云 | `/camera/depth/points` |
| 箱体相机系 Marker | `/camera/yolo/markers` |

### 4.5 常用启动参数

| 参数 | 作用 |
| --- | --- |
| `--mode logistics` | 自动任务模式 |
| `--mode manual` | 手动驾驶模式 |
| `--nav-source auto` | GLIM 可用时优先使用，否则本地定位 |
| `--nav-source glim` | 强制使用 GLIM；GLIM 无效时退出/停车 |
| `--nav-source localizer` | 强制使用本地定位估计 |
| `--nav-source truth` | 仅用于仿真调试的真值导航 |
| `--autostart` | 窗口打开后立即开始任务 |
| `--debug-arm-truth` | 仅抓取使用仿真真值 |
| `--debug-known-boxes` | 跳过 YOLO，使用已知箱体调试抓放 |
| `--ros-camera` | 打开 TCP 相机帧链路供 ROS 桥读取 |
| `--ros-camera-port PORT` | 修改相机 TCP 端口 |

## 5. 可选环境搭建

### 5.1 完整 CPU GLIM 环境

只有需要三维激光惯性定位时才执行完整环境搭建：

```bash
./scripts/setup_env.sh
./scripts/with_project_env.sh ./slam3d/validate_glim.sh
./run_sim.sh --nav-source glim --autostart
```

只安装 Python、跳过 GLIM：

```bash
./scripts/setup_env.sh --python-only
```

完整环境会在 `build/robocon-env/` 准备 Python 3.12、CPU 依赖、GLIM 源码、构建依赖和运行库。回到本地 venv 模式时重新设置 `ROBOCON_CONTROL_PYTHON`。

### 5.2 ROS 2/RViz 环境

ROS 2 安装应按对应发行版官方文档完成。Ubuntu 22.04 通常使用 ROS 2 Humble，Ubuntu 24.04 通常使用 ROS 2 Jazzy。安装后确认以下命令可用：

```bash
# 按已安装的发行版选择；脚本也会自动探测 Jazzy/Humble
source /opt/ros/jazzy/setup.bash
command -v ros2
command -v rviz2
python3 -c "import rclpy, numpy, PIL, visualization_msgs"
```

如果最后一条失败，先补齐 ROS 系统 Python 包，再运行 `scripts/run_camera_rviz.sh`；不要将 ROS 的 Python 依赖混装进项目 `.venv`。多个 ROS 发行版并存时可显式指定：`ROBOCON_ROS_SETUP=/opt/ros/jazzy/setup.bash ROBOCON_ROS_PYTHON=/usr/bin/python3 ./scripts/run_camera_rviz.sh`。

## 6. 编译验证与开发

修改 C++ 后：

```bash
export ROBOCON_CONTROL_PYTHON="$PWD/.venv/bin/python"
./scripts/build_native_control.sh
./scripts/test_native_control.sh
./scripts/with_project_env.sh python tests/check_native_control.py
```

当前维护中的原生控制测试包含 101 项用例；应用冒烟检查使用真实 ONNX 模型和 RGB-D 帧，推进有限控制周期并检查复位。这些检查不等同于八箱完整搬运或实机验收。

## 7. 功能和模块

自动任务只选右臂（`side=-1`），每次抓一个并送到对应归位区，顺序为 `4 → 5 → 6 → 7 → 0 → 1 → 2 → 3`。导航结束后进行箱体 XY 校准，进入机械臂工作范围后停止校准并抓取；放置通过 RGB-D 色块建立局部锚点，当前只支持地面放置，不包含叠放。放置完成后执行释放、收臂、短暂后退和返程，再进入下一箱观察位。

### 7.1 解耦后的任务代码

`sim/mission.py` 是统一导入入口，汇总 C++ 状态机和 Python 任务。修改具体行为时，按下表找到实现文件；原来的 `native/mission.cpp` 已不再总揽全部任务。

| 模块 / 类 | 实现 | 代码位置 | 主要职责 |
| --- | --- | --- | --- |
| `MissionController` | C++ | [native/mission_controller.cpp](native/mission_controller.cpp) | 顺序选箱、任务切换、完成确认与失败处理，串起抓一个送一个的闭环 |
| `ObserveTask` | C++ | [native/mission_observe.cpp](native/mission_observe.cpp) | 导航到当前箱观察位，等待新鲜类别、深度和定位 |
| `ReturnToPickupTask` | C++ | [native/mission_return_to_pickup.cpp](native/mission_return_to_pickup.cpp) | 放置后转向、规划返程，到达下一箱观察位 |
| `ReturnTask` | C++ | [native/mission_return.cpp](native/mission_return.cpp) | 返回起点的独立任务 |
| `ObstacleTour` | C++ | [native/mission_obstacle_tour.cpp](native/mission_obstacle_tour.cpp) | 障碍赛检查点推进、规划与路径跟随；默认物资任务不执行它 |
| `PickTask` | Python | [sim/mission_python.py](sim/mission_python.py) | 取箱接近、XY 校准、停稳、伸臂、接触与抬升 |
| `DeliverTask` | Python | [sim/mission_python.py](sim/mission_python.py) | 导航到归位区、色块校准、下放、释放、收臂与短时后退 |
| `RuleScoring` | Python | [sim/mission_python.py](sim/mission_python.py) | 计分与扣分记录 |
| `TaskState` | Python | [sim/mission_python.py](sim/mission_python.py) | 子任务状态、目标、路径、计时与说明数据 |
| 共享任务辅助函数 | C++ | [native/mission.cpp](native/mission.cpp) | 机身系取箱目标、坐标微调指令、角度与位姿辅助；由生成器维护 |
| 任务 API 与原生绑定 | Python / C++ | [sim/mission.py](sim/mission.py)、[native/module.cpp](native/module.cpp) | 保持统一构造和导入接口，将独立模块绑定到同一扩展 |

任务逻辑目前是 C++ 与 Python 混合实现，C++ 通过 pybind11 使用 Python 对象和服务，运行时仍需要 Python。`PickTask` 等四项保留在同一 Python 文件中，不代表已各自拆成独立文件。

### 7.2 底层控制和仿真服务

| 模块 | 实现 | 代码位置 | 主要职责 |
| --- | --- | --- | --- |
| 四足运动 | C++ | [native/robot.cpp](native/robot.cpp) | 观测、历史帧、ONNX 推理、PD 力矩与物理子步 |
| 机械臂控制 | C++ | [native/arms.cpp](native/arms.cpp) | 正逆运动学、动作路径、关节限速、覆盖与到位检查；由 Python 抓放任务调用 |
| 导航规划 | C++ | [native/planning.cpp](native/planning.cpp) | 空间地图、碰撞足迹、A* 规划、局部跟随和停滞检测 |
| 运行时仲裁 | C++ | [native/runtime.cpp](native/runtime.cpp) | 控制源选择、定位失效处理、速度限幅，依次更新机械臂和步态 |
| 控制兼容入口 | Python | [sim/robot.py](sim/robot.py)、[sim/arms.py](sim/arms.py)、[sim/scan_planner.py](sim/scan_planner.py) | 暴露 C++ 类与函数，供现有调用方使用 |
| 相机感知 | Python | [sim/perception.py](sim/perception.py)、[sim/yolo_detector.py](sim/yolo_detector.py) | RGB-D 渲染、YOLO OBB 推理、深度拟合和箱体关联 |
| 取放校准 | Python | [sim/landmark_localization.py](sim/landmark_localization.py)、[sim/place_calibration.py](sim/place_calibration.py)、[sim/zone_patch_detector.py](sim/zone_patch_detector.py) | 已知箱心辅助 XY 定位、放置色块筛选与局部锚点 |
| 定位服务 | Python / 外部 C++ 进程 | [sim/localization.py](sim/localization.py)、[sim/glim_bridge.py](sim/glim_bridge.py)、[slam3d/](slam3d/) | 本地定位、传感器模型与可选 GLIM 通信 |
| 仿真入口与实体 | Python | [sim/native.py](sim/native.py)、[sim/app.py](sim/app.py)、[sim/scene.py](sim/scene.py)、[sim/cargo.py](sim/cargo.py) | 原生窗口、周期调度、场景组合、箱体吸附和释放 |
| 可选 ROS 可视化 | Python / 配置 | [sim/ros_camera.py](sim/ros_camera.py)、[ros2/](ros2/) | 相机 TCP 输出、ROS 2 消息桥和 RViz 配置 |

当前启动链路：`run_sim.sh → 编译扩展 → sim.native → Simulator → native/runtime.cpp → MissionController → 对应子任务`。任务通过规划器生成底盘速度，通过机械臂控制器执行抓放。`--debug-arm-truth` 只切换抓取坐标来源，不切回旧任务实现。

详细数据流和 C++/Python 边界见[模块实现概览](docs/modules.md)与[C++ 控制说明](docs/cpp-control.md)。

部分问题与解决经验，见飞书文档(https://fcnmx4sod08s.feishu.cn/wiki/BSulwQ47ZiQ6FTkQb0scazeZn7c?from=from_copylink)
