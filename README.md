# xarm6-tetris-letbe

面向机器人竞赛单臂组俄罗斯方块任务的 ROS1 Noetic 工程。系统使用 xArm6 与
Orbbec Gemini 335，覆盖设备启动、二维/高度标定、视觉识别、拼装策略、抓放执行和
浏览器操作界面。主功能包是 [`src/letbe`](src/letbe)。

> English summary: A ROS Noetic backend and browser control panel for an
> xArm6/Gemini 335 block-picking competition task. The Chinese documentation is
> authoritative; start with [Installation](docs/01-installation.md) and
> [Operation](docs/08-operation.md).

## 当前边界

- Ubuntu 20.04、ROS1 Noetic、catkin、C++17。
- 相机装在机械臂末端，但正式识别发生在固定拍照姿态；任务坐标关系按固定视角平面
  标定处理，并非运动中的视觉伺服。
- 相机画面中必须稳定识别 35 个实物块，必选策略生成 34 个抓放命令。
- 所有运行参数集中在 [`src/letbe/config/app.yaml`](src/letbe/config/app.yaml)。
- 仓库默认机械臂 IP 为空、`dry_run: true`、高位关节转运关闭。
- 仓库中的标定系数与速度只是设备相关示例，不能直接作为另一套设备的实机参数。

## 最短启动路径

首次克隆与编译见[安装说明](docs/01-installation.md)。编译完成后，在仓库根目录逐行执行：

```bash
cd <workspace>
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

浏览器打开 <http://localhost:8088/run.html>。这个命令只启动控制页面，不会自动连接
或移动机械臂。页面中按顺序启动相机、矫正图链路和 xArm 驱动；输入机械臂 IP、看到
新鲜状态反馈、确认标定并通过运行检查后，才能启动必选或进阶任务。

正式上机前至少完成：

1. 保持干跑，确认相机、矫正图与 35 块识别稳定。
2. 按当前安装重新完成取料 XY、放置 XY、取料 Z、放置 Z 四组标定。
3. 低速验证抓点、放点、吸盘、关节转运和整轮可达性。
4. 明确启用真实执行后，在可急停且无人员进入工作区的条件下试运行。

详见[操作流程](docs/08-operation.md)和[安全说明](docs/09-safety.md)。

只采集后续分割训练用的方块顶面图片时，不启动上述控制前端，使用独立入口：

```bash
roslaunch letbe block_dataset_capture.launch
```

浏览器打开 <http://127.0.0.1:8090>。它只保存正式去畸变原图，识别叠加仅供观察；完整
说明见[方块顶面数据采集](docs/12-dataset-capture.md)。

## 系统组成

```text
浏览器控制页
    │ 启停/配置/标定/状态
calibration_ui_node
    ├── Orbbec 驱动 + image_proc
    ├── xArm ROS 驱动
    └── full_system.launch
          ├── planner_node：视觉 → 策略 → 可选转运准备 → 逐步调度
          └── move_service_node：抓取/高位转运/放置/吸盘/到位监控
```

具体 ROS 节点、话题、服务和数据流见[总体架构](docs/02-architecture.md)。

## 文档导航

| 文档 | 内容 |
| --- | --- |
| [01 安装](docs/01-installation.md) | 克隆、submodule、依赖、编译和环境检查 |
| [02 总体架构](docs/02-architecture.md) | 进程、数据流、ROS 接口和源码入口 |
| [03 配置](docs/03-configuration.md) | `app.yaml` 分区、默认值与配置生效方式 |
| [04 标定](docs/04-calibration.md) | 四组标定、采样、拟合、验证与精度控制 |
| [05 视觉](docs/05-vision.md) | 矫正、分割、识别、顶面精修和抓点定义 |
| [06 策略](docs/06-strategy.md) | 必选/进阶策略、同色块分配和路径代价 |
| [07 运动与 J6](docs/07-motion-and-j6.md) | 抓放轨迹、J6 语义和可选关节转运 |
| [08 操作](docs/08-operation.md) | 前端主流程、干跑、实机和任务启动 |
| [09 安全](docs/09-safety.md) | 软件保护边界与实机验收清单 |
| [10 故障排查](docs/10-troubleshooting.md) | Enter 后不动、转运回退、视觉与连接问题 |
| [11 测试](docs/11-testing.md) | 自动测试、离线验证和实机分级验收 |
| [12 数据采集](docs/12-dataset-capture.md) | 独立相机采集页、参数调节、单图保存和目录结构 |
| [开发工具](docs/development-tools.md) | 标定、回放、报告与诊断程序 |

## 仓库内容与可复现性

仓库包含主程序、网页前端、launch、示例配置、策略数据、自动测试和固定提交版本的
`xarm_ros`、`OrbbecSDK_ROS1` submodule。克隆时必须使用 `--recurse-submodules`。

运行现场产生的原始标定图片、采样 CSV、调试报告和速度报告默认不作为运行依赖，也不
纳入版本控制；它们可能包含设备位置与实验数据。需要复现实机精度时，应在目标设备上
重新采集并只提交经过确认的配置系数。

## 许可证

本仓库自有代码采用 [MIT License](LICENSE)。submodule 和第三方依赖分别遵循其上游
许可证。
