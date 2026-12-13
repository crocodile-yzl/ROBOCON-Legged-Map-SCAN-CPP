# C++ 控制

本项目的控制实现编译为 C++ 扩展，Python 负责外围服务。运行与测试不需要原 Python 项目目录。
完整的控制、感知、定位和仿真服务调用关系见 [模块实现概览](modules.md)。

## 模块边界

| 控制模块 | C++ 源码 | 兼容入口 |
| --- | --- | --- |
| 步态观测、五帧历史、ONNX 推理、PD 力矩、物理子步 | `native/robot.cpp` | `sim/robot.py` |
| 机械臂 IK/FK、抓放路径、关节限速、覆盖与到位检查 | `native/arms.cpp` | `sim/arms.py` |
| 场地图、碰撞足迹、A*、局部跟随与停滞检查 | `native/planning.cpp` | `sim/scan_planner.py` |
| 调度、观察、返程与返箱状态 | `native/mission_controller.cpp`、`mission_observe.cpp`、`mission_return.cpp`、`mission_return_to_pickup.cpp` | `sim/mission.py` |
| 障碍航线 | `native/mission_obstacle_tour.cpp` | `sim/mission.py` |
| 取箱、放置、计分与任务状态数据 | Python 实现 | `sim/mission_python.py`，由 `sim/mission.py` 导出 |
| 控制源选择、失效停车、速度限幅与执行顺序 | `native/runtime.cpp` | `sim/app.py` 调用原生入口 |

原生控制模块编译为 `sim._control_native`，由 Python 兼容入口加载。调度、部分任务状态、规划、机械臂和运动控制的决策在编译后的 C++ 中执行；取箱、放置、计分及任务状态数据保留在 Python。
YOLO、RGB-D、定位估计、相机 ROS 桥、界面、场景配置和箱体物理实体接口继续由 Python 提供。
C++ 与这些服务通过 pybind11 交换对象和 NumPy 数据；这版仍需 Python 运行环境。

步态推理使用 ONNX Runtime C API，PD 和 MuJoCo 步进在 C++ 中执行。
每个控制周期为 0.02 秒，包含十次 0.002 秒物理步；传感器回调在每个子步后执行。
模型和物理数据由原有仿真持有，原生控制器操作同一份数据。
控制器保留模型和数据对象的引用，构造后这两个属性及底层地址元数据只读；索引数组返回独立快照。
动作和站姿数组可更新，但必须是 12 个有限数值；原生入口与子步回调边界会检查数组，避免越界访问。

机械臂、规划和少量兼容函数仍由构建期生成的 `.cpp` 提供；任务代码按模块使用手写 C++ 或 Python 实现。
`native/reference/` 用于离线对照与重新生成，不会在运行时执行。
手写 C++ 应编辑对应模块文件；生成器只负责 `native/mission.cpp` 中保留的兼容函数。

## 构建

先按 [README](../README.zh-CN.md) 安装 `requirements-native.txt`。最小本地环境使用：

```bash
cd ROBOCON-Legged-Map-SCAN-CPP
export ROBOCON_CONTROL_PYTHON="$PWD/.venv/bin/python"
./scripts/build_native_control.sh
```

构建需要 C++17 编译器、CMake，以及项目环境中的 MuJoCo、ONNX Runtime 和 Python 开发文件。
编译依赖在 `native/_deps/`，构建目录为 `native/build/`，扩展输出到副本的 `sim/`。
已有工作站可能通过 `build/` 链接复用项目环境；这不是新克隆的必要条件。新增控制器不写入共享环境。

修改 C++ 后重新运行构建命令，再重启仿真。原生模块加载失败时应先修复构建，不能据此把 Python 对照控制当成 C++ 验证结果。

## 同时启动仿真和 RViz

```bash
cd ROBOCON-Legged-Map-SCAN-CPP
./scripts/run_camera_rviz.sh --with-sim -- \
  --debug-arm-truth --nav-source auto --autostart
```

这是最近使用的 YOLO 识别、估计位姿导航和机械臂真值抓取调试组合。
完整启动参数与 RViz 话题见 [启动指南](running.md)。
脚本会先完成 C++ 构建，再开始等待相机连接，首次编译耗时不会占用相机启动超时。

## 对照验证

迁移按运动、机械臂与导航、任务状态机三个阶段对照 Python 参考实现。
交付时选定的 101 项用例通过：运动 6 项、机械臂/规划/杆件安全 16 项、任务/返回/移交 33 项、地标校准 33 项、指令执行顺序 5 项、对象/数组安全 8 项。
测试使用副本内的参考快照，生产控制不依赖原目录。可重复运行：

```bash
cd ROBOCON-Legged-Map-SCAN-CPP
./scripts/test_native_control.sh
```

实际应用冒烟检查使用四类 YOLO、640×360 RGB-D 和估计位姿导航，推进 26 个控制周期到首箱观察任务，复位后再推进 6 个周期。
可通过 `./scripts/with_project_env.sh python tests/check_native_control.py` 重复检查，记录写入忽略的 `work/native-control/`。
测试中的步态观测、动作、力矩和物理状态与参考一致；机械臂随机样本最大绝对误差约 `5.55e-16`。
选定入口不代表运行了所有历史测试；完整旧测试中的替身兼容性仍需单独处理。
有限步数的冒烟检查不等价于八箱完整搬运验收；这版也不预先承诺速度提升。

当前采用右臂单箱顺序、XY 校准、放置目标回收 3 cm、0.8 秒倒退、释放验证以及返程两次原地转向。
