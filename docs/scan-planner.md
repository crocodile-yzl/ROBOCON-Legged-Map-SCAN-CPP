# SCAN-Planner 导航实现说明

面向 *SCAN-Planner: Spatial Collision-Aware Local Planning for Route-Guided
Long-Range Quadruped Navigation*（arXiv:2602.12667）在 MuJoCo 仿真里的本地实现。
代码在 [`sim/scan_planner.py`](../sim/scan_planner.py)，入口是 `ScanPlanner` 与
`ScanPathFollower`，任务层（[`sim/mission.py`](../sim/mission.py)）只通过
`plan()` / `command()` 两个接口调用，和旧导航保持兼容。

## 论文三条主线与代码映射

| 论文要素 | 本实现 |
| --- | --- |
| 偏航感知的双圆柱足迹 | `TwinCylinder`：半径 0.235 m，沿航向 ±0.15 m 两个圆柱；`ScanPlanner.free_pose()` 连续偏航整机检查 |
| 膨胀三维占据地图上的稀疏查询 | `SpatialMap`：0.10 m × 0.10 m × 0.10 m 体素，`occupancy[nz, nx, ny]`；按机体扫掠高度带 `[0.02, 0.62] m` 折叠成 `blocked_body`，高于机体的悬挑结构与低于 0.10 m 的地面标线不参与碰撞 |
| 地面跟随面上的投影 A* + z 梯度抑制 | `SpatialMap.height / slope` 由可行走几何（地面、台阶、坡道三角面、桥）插值；`_a_star_core()` 边代价 `step * (1 + 0.55·slope)`，`slope > 1.25`（约 51°）直接禁行 |
| 机器人中心滑动地图与边界回退 | `ScanPlanner.local_grid()` 取机体周围 2.6 m 窗口；`ScanPathFollower._sweep_free()` 只在窗口内否决，窗口外视为未知可通行；窗口内长时间无解 → 刹车并上报 `stuck`，任务层带 `extra_clearance` 重规划；A* 首次失败时用 0.82 倍足迹做边界回退重试 |
| 局部轨迹优化 | `ScanPathFollower._choose_target()`：每个控制拍在 9 个航向偏置（±0.12…±0.70 rad）上生成候选目标，沿圆弧扫掠检查双圆柱足迹，代价 = 1.4·|偏置| + 0.55·偏离全局航线 + 0.10·偏置²；全部不可行则刹车 |

## 全局搜索细节

* 状态 `(i, j, k)`：栅格单元 + 8 个航向分箱；起点分箱取真实偏航，目标接受任意分箱。
* 邻居：8 邻域 × 3 个航向变化；斜向移动额外检查两个正交邻格，避免切角穿墙。
* 运动代价：步长 × 坡度权重 + 0.08/分箱的转向代价（抑制锯齿）。
* 每个航向分箱的构型空间由 `_heading_grids()` 预计算：`blocked_body ⊕ 足迹核`（`scipy.ndimage.binary_dilation`），
  因此节点检查是 O(1) 查表；局部执行层才使用真正的稀疏点查询。
* 路径后处理：连续偏航足迹做视线捷径平滑（`smooth()`），再按 0.25 m 重采样。

## 与旧导航的差异

| | 旧（占据栅格） | 新（SCAN-Planner） |
| --- | --- | --- |
| 足迹 | 半径 0.26 m 圆盘膨胀 | 双圆柱，横向 0.235 m、纵向 0.385 m |
| 障碍表示 | 2D 栅格，`hi_z ≥ 0.14` 一律阻挡 | 3D 体素 + 机体高度带，悬挑/贴地装饰区分 |
| 搜索 | 2D A*，无朝向 | 2D A* × 8 航向分箱（偏航感知） |
| 地形 | 平面对待 | 地面跟随高度面，坡度进入代价并限制最大可走坡度 |
| 执行 | 纯跟踪 + 卡死检测 | 纯跟踪 + 滑动窗口扫掠足迹 + 航向候选避让 + 刹车/回退 |
| 横杆门 | 手写“先到门口再穿门”的强制路径 | 由 1 m 门宽与双圆柱足迹自然通过（验收用例已覆盖） |

## 参数

| 参数 | 值 | 位置 |
| --- | --- | --- |
| 体素分辨率 / z 层高 | 0.10 m / 0.10 m | `SpatialMap.__init__` |
| 栅格范围 | x ∈ [-7, 14]，y ∈ [-2.92, 2.92] | 同上 |
| 机体高度带 | 0.02–0.62 m | `BODY_BAND` |
| 双圆柱半径 / 偏置 | 0.235 m / 0.15 m | `TwinCylinder` |
| 航向分箱 | 8（45°） | `HEADINGS` |
| z 梯度权重 / 最大坡度 | 0.55 / 1.25 | `Z_GRAD_WEIGHT` / `MAX_SLOPE` |
| 转向代价 | 0.08 / 分箱 | `TURN_COST` |
| 局部窗口 | 2.6 m | `ScanPathFollower.command` |
| 扫掠采样步距 | 0.14 m（候选）/ 0.10 m（验收） | `_sweep_free` / `check_planner.py` |

调参建议：场地变窄先减小 `TwinCylinder.radius`（会同时放松 A* 分箱空间），
坡道变陡再调 `MAX_SLOPE`；把 `Z_GRAD_WEIGHT` 调到 0 就退化成“只有坡度禁行、没有坡度惩罚”。

## 验收

```bash
./scripts/with_project_env.sh python tests/check_planner.py
```

9 条航线（仓储取箱位、箱间横移、归位区、越障各段、横杆门穿越、返回起点）全部通过，
并且每条路径都用**连续偏航**的双圆柱足迹逐 0.1 m 复检，不只是 A* 的 8 个分箱。
典型耗时 6–130 ms/次（0.8–8 m 航线，约 4000 个 A* 节点），地图构建约 0.25 s（仅一次）。

仿真里的端到端观察：越障模式 90 s 内依次到达高墙、单木桥、砖木坑、沟壑组合检查点；
任务赛 60 s 内完成两次取箱、进入归位区，规划调用 13 次、失败 0 次、局部刹车 0 次。

## 已知限制

* `--nav-source truth` 用仿真真值作为导航位姿，仅用于本地演示；生产链路应使用
  GLIM（`auto` / `glim`）。本工作区未构建 `build/glim-conda-runtime`，因此默认 truth。
* 全局地图是静态几何一次性构建的，不随物资（`cargo`）移动更新；物资在每个规划调用里
  以“已含机身余量的禁止圆心盘”注入，沿用任务层原有标定。
* 该机器上控制拍本身约 100 ms（策略推理 + 感知 + 50 Hz 物理），仿真以约 0.2× 实时运行，
  与渲染无关；原生 viewer 每帧只占约 4 ms。
* 地图是 2.5D 高度面 + 3D 体素带，不做机体姿态（俯仰/横滚）对足迹的修正；越障坡道较缓时够用。
