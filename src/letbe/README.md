# letbe ROS 包

本目录是工程的主 ROS1 Noetic 功能包，包含视觉、标定、策略、运动执行、
浏览器控制页、launch、配置和测试。

项目入口、完整启动命令和文档导航请阅读仓库根目录的 [`README.md`](../../README.md)。

常用入口：

- `launch/calibration_ui.launch`：推荐入口，只启动浏览器控制服务，由页面管理其余进程。
- `launch/vision_debug.launch`：视觉调试，不控制机械臂。
- `launch/vision_only.launch`：视觉、策略和坐标变换干跑。
- `launch/block_dataset_capture.launch`：独立启动相机、去畸变链路与单图数据采集页，不连接机械臂。
- `launch/full_system.launch`：规划器和单步执行器；只应由确认过配置的操作流程启动。
- `config/app.yaml`：唯一主配置，公开默认值保持干跑和保守安全设置。
- `bd/`：标定采样、拟合和验证工具。
- `test/`：算法、配置、控制流程和公开仓库契约测试。

不要直接复用仓库内的设备相关标定系数上机。安装、架构、标定、视觉、运动和安全说明
均位于仓库 [`docs/`](../../docs) 目录。
