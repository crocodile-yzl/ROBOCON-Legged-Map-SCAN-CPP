# 任务箱 PNG 标签（200 × 200 × 200 mm）

当前仿真使用四张随项目提供的图标标签 PNG，默认启用。

| 类别 | 当前项目中的 PNG | 图案 |
| --- | --- | --- |
| food | `sim/assets/labels/food.png` | 绿色食品图标 + 食品文字 |
| tool | `sim/assets/labels/tool.png` | 灰色工具图标 + 工具文字 |
| instrument | `sim/assets/labels/instrument.png` | 蓝色仪器图标 + 仪器文字 |
| medicine | `sim/assets/labels/medicine.png` | 红色药品图标 + 药品文字 |

四张图片均为 512 × 512 RGB PNG。运行时只依赖当前项目内的副本，不需要 Go2 项目目录。

## 材质与渲染

`sim/scene.py` 为每个类别生成一组纹理和材质：

```xml
<texture name="box_label_food" type="2d" file="labels/food.png" />
<material name="box_label_food_mat" texture="box_label_food" texrepeat="1 1" texuniform="false" />
```

纹理路径相对 `sim/assets/scene.xml` 解析。8 个 `block_<i>_geom` 都引用对应材质，并使用
`rgba="1 1 1 1"`，避免将类别色再乘到 PNG 上、染色白底。MuJoCo 原生 box 将整张图映射到六个面，
各面的文字方向由引擎决定。

替换 PNG 后重新启动仿真即可加载；修改场景生成器后可显式重建：

```bash
./scripts/with_project_env.sh python -m sim.scene
./run_sim.sh
```

## 感知边界

当前使用真实 YOLO OBB 模型读取 MuJoCo 渲染的 PNG 图案，不再根据纹理名称、geom ID
或颜色元数据分类。模型输出标签面的旋转框；对齐深度拟合可见面的平面，再向箱内偏移半边长
得到箱心。同一个箱子的多个可见标签面按空间位置合并。

更换贴图可能改变识别结果。验证中保持纹理名和几何元数据不变，将食品 PNG 像素换为药品图案，
模型会改判药品；改成白纸后检测消失。相机坐标到估计世界坐标、类别未知时的搜索及初始几何先验的边界见
[YOLO 接入说明](yolo-perception.md)。

## 验收

```bash
MUJOCO_GL=egl ./scripts/with_project_env.sh python tests/check_box_labels.py
MUJOCO_GL=egl ./scripts/with_project_env.sh python tests/check_yolo_perception.py
MUJOCO_GL=egl ./scripts/with_project_env.sh python tests/check_sim.py
```

贴图检查逐一核对全部 8 个箱子：编译后的纹理像素必须与本地原始 PNG 一致，原生渲染必须保留白底，
真实模型检查独立覆盖 8 个箱子的分类/箱心、像素替换、空白输入与深度投影。抓取检查覆盖双臂对位、吸附、携带和收臂。

RViz 预览：启动 `./run_sim.sh --ros-camera`，再运行 `./scripts/run_camera_rviz.sh`，
Color Camera 中应出现上述图标与中文文字，Depth Preview 保留箱体的深度轮廓。

![当前 PNG 标签的 MuJoCo 渲染](media/box-labels.png)

## 归位区

| 类别 | 归位区中心 (x, y) |
| --- | --- |
| food | (12.85, −1.35) |
| tool | (12.85, −0.45) |
| instrument | (12.85, 0.45) |
| medicine | (12.85, 1.35) |
