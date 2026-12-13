# 启动与调试

先按 [README](../README.zh-CN.md) 安装依赖并构建 C++ 控制扩展。以下命令均在仓库根目录执行。
使用本地 venv 时，在每个新终端设置解释器：

```bash
cd ROBOCON-Legged-Map-SCAN-CPP
export ROBOCON_CONTROL_PYTHON="$PWD/.venv/bin/python"
```

已有完整 Conda/GLIM 环境可继续使用，见 [环境复现说明](reproduction.md)。

## 默认 YOLO 与估计导航

```bash
./run_sim.sh --nav-source auto --autostart
```

`auto` 优先使用可用的 GLIM，否则使用本地定位估计；不启用真值底盘导航。
YOLO 使用 `sim/assets/task_boxes_obb.onnx`，其来源、哈希和四类映射保存在相邻的
`task_boxes_obb.provenance.json`。记录中的训练机绝对路径仅用于溯源，不是运行依赖。
分类来自实际 RGB 图像；导航结束后保留箱体地标 XY 校准，相机不校准机身高度。

当前抓取调试组合：

```bash
./run_sim.sh --debug-arm-truth --nav-source auto --autostart
```

`--debug-arm-truth` 仅为抓取提供真实箱体和机身位姿，放置仍走估计定位及色块校准。
`--debug-known-boxes` 会跳过 YOLO，正常识别时不要添加。
去掉 `--autostart` 可以先看图像，再按空格启动任务。修改源码或启动参数后重新构建/启动。

| 操作 | 按键 |
| --- | --- |
| 启动/暂停自主任务；手动模式停车 | 空格 |
| 暂停 | P |
| 复位 | R |
| 任务 / 手动模式 | 1 / 2 |
| 手动移动 / 原地偏航 | W、A、S、D / J、L（按键切换） |
| 退出 | Q 或 Esc |

手动入口：`./run_sim.sh --mode manual --nav-source auto`。

## 同时打开 RViz

RViz 和相机桥需要 **ROS 2 Humble 或 Jazzy**，与仿真 Python 解释器分开运行。
脚本会优先探测 Jazzy，再探测 Humble；多个发行版并存时可设置
`ROBOCON_ROS_SETUP=/opt/ros/jazzy/setup.bash` 和
`ROBOCON_ROS_PYTHON=/usr/bin/python3`。
已安装 ROS/RViz 后：

```bash
./scripts/run_camera_rviz.sh --with-sim -- \
  --debug-arm-truth --nav-source auto --autostart
```

脚本会构建扩展，启动 MuJoCo 窗口、相机桥和 RViz；去掉 `--debug-arm-truth` 则使用正常抓取。
给已启动的仿真另开 RViz 时，仿真须带 `--ros-camera`：

```bash
# 终端 1
./run_sim.sh --ros-camera --nav-source auto --autostart
# 终端 2（仓库根目录）
./scripts/run_camera_rviz.sh
```

默认 TCP 相机端口为 `8765`，`ROS_DOMAIN_ID=42`，RViz 配置是 `ros2/rviz/camera.rviz`。
固定坐标系为 `camera_optical_frame`；桥转发同帧检测，不另跑模型。

| 内容 | 话题 |
| --- | --- |
| YOLO 旋转框、类别和置信度 | `/camera/yolo/image` |
| 原始 RGB | `/camera/color/image_raw` |
| 深度预览 | `/camera/depth/colorized` |
| 深度点云 | `/camera/depth/points` |
| 箱体相机系坐标 | `/camera/yolo/markers` |

端口修改需两侧一致，例如 `./run_sim.sh --ros-camera --ros-camera-port 8766` 和
`./scripts/run_camera_rviz.sh --port 8766`。开新实例前先正常关闭旧实例，避免端口和发布者重复。

## 当前任务流程与范围

右臂单箱搬运，顺序 `4 → 5 → 6 → 7 → 0 → 1 → 2 → 3`。
粗导航结束后做 XY 校准，进入原机械臂工作范围后停止校准并抓取。
地面放置使用 RGB-D 色块校准，只要求进入允许的机械臂工作范围，保留支撑、帧新鲜度和 IK 检查。
放置目标在机身 X 方向回收 3 cm；释放后倒退运动 0.8 秒，释放稳定验证窗口保留为 1.6 秒。

返程先原地面向地图中轴，上半场朝下、下半场朝上；到中央通道入口后，再原地朝取货区转向。
转向指令的前向/横向速度均为零，按估计航向判定到位。
到下一箱观察位后恢复取箱转正和校准；失败停住，不跳过当前箱。
这些是当前实现流程，尚不代表完成八箱物理验收。

## 常见问题

| 现象 | 处理 |
| --- | --- |
| 原生扩展加载失败 | 用相同 `ROBOCON_CONTROL_PYTHON` 重新运行构建脚本，再重启 |
| 自主任务速度为零 | 检查终端任务日志、定位有效性/时效、当前状态和校准门槛 |
| GLIM 不可用 | `auto` 可使用本地估计；强制 GLIM 前按完整环境说明构建并验证 |
| RViz 无图像 | 检查仿真 `--ros-camera`、端口、桥日志、ROS domain 和固定坐标系 |
| 模型加载报错 | 检查模型文件与 provenance；不通过真值识别回退掩盖问题 |

问题反馈时附启动命令、最后的 `[mission …]` 日志、任务状态和是否开启调试真值。
