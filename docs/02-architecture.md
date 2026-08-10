# 总体架构

## 1. 设计边界

`letbe` 是竞赛任务后端与本地浏览器控制面的组合，不是通用机械臂框架。它解决四件事：

1. 把固定拍照姿态下的 rectified 彩色图变成块类型、顶面抓点和姿态。
2. 把图像/棋盘坐标转换为机械臂抓取与放置坐标。
3. 生成满足任务规则的放置方案，并为同色实物块选择执行次序。
4. 在 xArm ROS 服务之上执行抓放，同时进行 J6 规划、预检和实时保护。

相机虽然安装在末端并随机械臂运动，但正式识别只在 `standby_pose` 拍照。机械臂离开
该姿态后不会依据连续图像修正路径，因此坐标模型属于固定视角的平面标定，不是眼在手上
视觉伺服。

## 2. 运行结构

```text
浏览器 /run.html
      │ HTTP
      ▼
calibration_ui_node
      ├── 启停 orbbec_camera
      ├── 启停 image_proc（image_raw + camera_info → image_rect_color）
      ├── 按页面 IP 启停 xarm6_server.launch
      ├── 写入 app.yaml（写前校验并生成备份）
      ├── 管理标定采样/拟合/回写
      └── 启动 full_system.launch
                │
        ┌───────┴────────┐
        ▼                ▼
 planner_node      move_service_node
 视觉/策略/预检      单步抓放执行器
        │ /letbe/move_once │
        └───────────────►│
                         ▼
                   xArm ROS 服务与状态
```

`calibration_ui_node` 是进程管理器和本地 HTTP 服务。它继承启动它的 ROS 环境，不会
在子进程中硬编码 source 某个工作空间。因此必须从正确 source 的终端启动控制页。

## 3. 主节点职责

### `calibration_ui_node`

- 提供 `web/calibration_ui` 静态页面和 JSON 接口。
- 启停相机、`image_proc`、xArm 驱动和任务运行进程。
- 订阅原图、annotated 图、机械臂状态、规划状态和执行状态。
- 只有收到新鲜 `/xarm/xarm_states`、用户确认当前标定且运行配置校验通过，才允许正式任务。
- 页面保存参数会更新 `config/app.yaml`，并返回备份路径。
- 提供显式 `go_home` 与预检后执行授权；运行进程活动时拒绝并发回零。

### `planner_node`

- 移动到固定拍照姿态，订阅 `/camera/color/image_rect_color`。
- 执行视觉链路、35 块门槛、必选或进阶策略、坐标变换和路径分配。
- 实机模式下调用 xArm IK/FK 与混合原语 only-check 服务，生成冻结的全轮 J6 计划。
- 增强 J6 模式下等待 `/letbe/authorize_execution` 的单轮授权，并在授权后复核实时状态。
- 发布 `/letbe/planning_status` 和 `/letbe/vision/annotated`。
- 逐步调用 `/letbe/move_once`，不直接实现吸盘抓放细节。

### `move_service_node`

- 提供 `/letbe/move_once`，一次请求代表一个块的完整抓取和放置。
- 执行接近、下降、吸取、抬升、高位传送、下降、释放和撤离。
- 选择笛卡尔或预检后的关节高位传送，并在运动期间读取真实关节反馈。
- 在携带状态、J6 硬限位、超时、服务返回值等条件异常时明确失败。
- 发布 `/letbe/execution_status`。

## 4. 关键 ROS 接口

默认接口由 `config/app.yaml` 决定：

| 类型 | 名称 | 用途 |
| --- | --- | --- |
| 图像订阅 | `/camera/color/image_rect_color` | 正式视觉与标定统一输入 |
| 状态订阅 | `/xarm/xarm_states` | TCP、六关节和连接新鲜度 |
| 图像发布 | `/letbe/vision/annotated` | 识别和抓点叠加结果 |
| 状态发布 | `/letbe/planning_status` | 当前规划步骤、J6 选择、错误信息 |
| 状态发布 | `/letbe/execution_status` | 当前运动段、携带状态、J6 和错误 |
| 业务服务 | `/letbe/move_once` | 单块抓放请求/结果 |
| 业务服务 | `/letbe/authorize_execution` | 增强模式整轮预检后的单次执行授权 |
| xArm 服务 | `/xarm/move_lineb`、`/xarm/move_joint` | 笛卡尔融合轨迹与关节运动 |
| xArm 服务 | `/xarm/solve_ik`、`solve_fk` | 最终候选的运动学验证 |
| xArm 服务 | `/xarm/check_motion_path` | 按真实笛卡尔/关节顺序做整轮控制器预检 |
| xArm 服务 | `/xarm/check_cartesian_path`、`check_joint_path` | 单一原语检查与起点漂移后的局部重查 |
| xArm 服务 | `/xarm/vacuum_gripper_set` | 吸盘控制 |

实际名称可能由 namespace 和配置改变，排查时以 `rosservice list`、`rostopic list` 和
运行日志为准。

## 5. 数据在一轮任务中的流动

1. 页面启动设备并确认状态；正式启动按钮写入经校验的运行配置。
2. `planner_node` 到拍照姿态，等待用户确认 annotated 画面。
3. 视觉输出每个实物块的类型、方向、顶面抓点和像素 yaw，同时识别托盘 140 个网格点。
4. 标定模型把像素变成机械臂平面坐标；视觉托盘模式把棋盘点先映射到像素，静态模式
   则直接使用棋盘到机器人变换。两种模式再分别计算抓取/放置 Z。
5. 策略生成目标序列，assignment 只在同色剩余实物块之间选择，不改策略放置次序。
6. 全轮 J6 规划通过 IK、分支连续性和硬边界检查选定每一步语义等价角；计划随后冻结。
7. 连续角或 `joint_ik` 高位转运开启时，页面等待操作者点击“开始执行”；授权后规划器
   再次复核实时反馈。两个增强功能都关闭时本步自动通过。
8. `move_service_node` 按冻结计划执行，每段仍检查真实反馈和 J6 硬边界。
9. 任一步失败即停止后续调度并通过状态 topic 与页面显示原因。

各环节细节分别见[标定](04-calibration.md)、[视觉](05-vision.md)、[策略](06-strategy.md)
和[运动与 J6](07-motion-and-j6.md)。

## 6. 源码导航

| 路径 | 职责 |
| --- | --- |
| `src/letbe/src/vision.cpp`、`target.cpp` | 图像预处理、轮廓分类、内码与抓点 |
| `src/letbe/src/top_face_refiner.cpp` | HSV 顶面候选与质量门槛 |
| `src/letbe/src/runtime_config.cpp`、`vision_pipeline.cpp` | XY/Z 模型读取与坐标解析 |
| `src/letbe/src/strategy.cpp` | 必选和进阶放置策略 |
| `src/letbe/src/vision_pipeline.cpp` | 坐标解析、同色实物块分配与路径代价 |
| `src/letbe/src/yaw_run_search.cpp`、`adaptive_j6_path.cpp` | 快速语义搜索与最终候选自适应验证 |
| `src/letbe/src/controller_motion_plan.cpp` | 真实混合运动顺序和关节转运回退 |
| `src/letbe/src/j6_safety_planner.cpp`、`j6_run_search.cpp` | J6 边界、冻结计划与执行期复核 |
| `src/letbe/src/planner_node.cpp` | 一轮任务编排与预检 |
| `src/letbe/src/move_service_node.cpp` | 单块真实运动执行 |
| `src/letbe/src/calibration_ui_node.cpp` | HTTP 控制面和子进程生命周期 |
| `src/letbe/web/calibration_ui` | 浏览器前端静态资源 |
