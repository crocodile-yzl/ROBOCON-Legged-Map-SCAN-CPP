# 项目文档索引

从仓库 [英文 README](../README.md) / [中文 README](../README.zh-CN.md) 完成最小环境搭建，
日常运行见 [启动与调试](running.md)。

| 文档 | 内容 |
| --- | --- |
| [启动与调试](running.md) | 当前 YOLO、机械臂调试、估计定位、仿真与 RViz 命令 |
| [模块实现概览](modules.md) | 调用链、模块入口、算法概要、坐标流与真值使用边界 |
| [Go2 GitHub 调研](go2-github-research.md) | 官方 SDK/ROS 2、定位导航、RGB-D、机械臂参考及当前工程适配点 |
| [C++ 控制](cpp-control.md) | 原生模块边界、构建、测试与已验证范围 |
| [工作空间结构](workspace.md) | 源码、资源、脚本、测试和生成文件的位置 |
| [四类 YOLO 与校准](yolo-perception.md) | OBB 来源、类别映射、相机坐标、XY 校准与显示 |
| [箱体标签](box-label-guide.md) | 贴图、渲染和识别校准 |
| [SCAN-Planner](scan-planner.md) | 足迹、地图、全局规划和局部执行的技术说明 |
| [完整环境与复现记录](reproduction.md) | Conda/GLIM 安装、历史网页前端和阶段验收记录 |
| [GLIM](../slam3d/README.md) | 可选激光惯性定位桥的构建和配置 |
| [比赛规则 V2.0](rules/2027年足式机器人挑战赛-V2.0.pdf) | 原始规则 PDF |
| [贡献指南](../CONTRIBUTING.md) | 修改范围、测试选择、问题与 PR 提交说明 |
| [第三方声明](../THIRD_PARTY_NOTICES.md) | 第三方许可与模型/资源来源 |

当前入口描述的是右臂单箱、C++ 控制和地面放置。历史阶段的验收结论以相关技术文档中的范围说明为准。
`media/` 保存文档图片和动画，`yolo-license.txt` 保存移植检测解码代码的原许可。
