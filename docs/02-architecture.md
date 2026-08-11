# 总体架构

## 1. 工程边界

`letbe` 是单臂组任务的 ROS1 后端和本地浏览器控制面，不是通用机械臂框架。它完成：

1. 固定拍照姿态下的图像矫正、方块分类、顶面抓点与姿态估计；
2. 取料区和放置区的像素/棋盘坐标到机械臂坐标变换；
3. 必选或进阶拼装策略、同色实物分配与路径代价优化；
4. xArm6 抓放、吸盘控制、到位监控，以及可选的高位关节转运。

相机安装在末端，但正式识别只发生在 `execution.standby_pose`。离开拍照姿态后没有视觉
伺服，因此当前模型是固定视角平面标定。

## 2. 运行结构

```text
浏览器 /run.html
      │ HTTP/JSON
      ▼
calibration_ui_node
      ├── 相机与 image_proc
      ├── 页面 IP → xarm6_server.launch
      ├── app.yaml 校验、备份、写入
      └── full_system.launch
                │
        ┌───────┴────────┐
        ▼                ▼
 planner_node      move_service_node
 视觉/策略/候选准备   单块抓放/实时转运选择
        │ /letbe/move_once │
        └───────────────►│
                         ▼
                    xArm ROS 服务
```

控制页继承启动终端已经 source 的 ROS 环境，不硬编码工作空间。必须从正确工作空间启动。

## 3. 节点职责

### `calibration_ui_node`

- 提供控制页和 JSON API；
- 启停相机、矫正图、xArm 驱动和任务进程；
- 允许在页面修改同型号机械臂 IP，重启驱动后使用新地址；
- 只有 xArm 反馈新鲜、连接就绪且用户确认标定后才开放正式任务；
- 保存配置前校验类型和范围，并生成备份；
- 提供拍照位姿、任务旁回零和高位转运的“开始执行”按钮。

### `planner_node`

- 到拍照姿态，运行视觉、数量门槛、策略、坐标变换和同色分配；
- 抓取 yaw 固定使用配置，放置 yaw 只应用形状允许的语义等价角；
- 高位关节转运关闭时，直接逐步调度原笛卡尔抓放；
- 开启时，每步最多进行 `preparation_ik_attempts` 次端点 IK，并用 FK 验证，随后等待一次
  人工执行授权；准备失败的步骤保留为笛卡尔回退，不阻断整轮；
- 发布 annotated 图和规划状态，逐步调用 `/letbe/move_once`。

### `move_service_node`

- 一次 `/letbe/move_once` 完成一个方块的抓取、转运、放置；
- 在抓取抬升到安全高度后读取实时六关节状态；
- 有候选时按实时总关节行程排序，检查 J1–J5/J6 跳变，再调用控制器
  `/xarm/check_joint_path`；
- 检查通过才连续排队 `/xarm/move_jointb` 高位关节转运和 `/xarm/move_lineb`
  放置下降，只在最终接触点等待停稳；
- 候选、反馈或检查在关节命令发出前失败时，当前步骤自动使用原笛卡尔高位段；
- 关节命令一旦发出后再失败，立即停止后续动作并保持吸盘，避免持物状态下盲目回退；
- 所有运动都通过新鲜反馈、控制器错误、姿态/关节容差和超时判断完成。

## 4. 关键 ROS 接口

| 类型 | 默认名称 | 用途 |
| --- | --- | --- |
| 图像订阅 | `/camera/color/image_rect_color` | 正式视觉和标定输入 |
| 机械臂状态 | `/xarm/xarm_states` | TCP、六关节、状态与错误 |
| 图像发布 | `/letbe/vision/annotated` | 检测、抓点和托盘结果 |
| 状态发布 | `/letbe/planning_status` | 准备/授权状态 |
| 状态发布 | `/letbe/execution_status` | 步骤、运动段、持物和转运模式 |
| 业务服务 | `/letbe/move_once` | 单块抓放 |
| 业务服务 | `/letbe/authorize_execution` | 高位转运开启时的一次执行授权 |
| xArm 运动 | `/xarm/move_lineb`、`/xarm/move_jointb` | 笛卡尔融合段与关节融合转运 |
| xArm 运动学 | `/xarm/solve_ik`、`/xarm/solve_fk` | 转运端点候选准备 |
| xArm 路径检查 | `/xarm/check_joint_path` | 从实时关节状态到候选目标的只检查 |
| 吸盘 | `/xarm/set_controller_dout` | 控制吸盘数字输出 |

接口可由 namespace 或配置改变，现场以 `rosservice list`、`rostopic list` 和日志为准。

## 5. 一轮数据流

1. 页面启动设备，输入 IP，确认当前标定；
2. 任务到拍照姿态，视觉窗口确认后生成业务命令；
3. `dry_run=true` 只输出识别、策略和坐标，不控制机械臂；
4. 实机且转运关闭：不做 IK 准备、不等待“开始执行”，直接走原笛卡尔流程；
5. 实机且转运开启：有限端点 IK/FK 准备完成后，页面按钮变为“开始执行”；
6. 每一步依次执行接近、下降、吸取、抬升、融合转运至接触点、释放、撤离；
7. 每步转运在实时状态下决定 `joint_blended` 或 `cartesian_fallback`；
8. 任一已发出运动命令的失败都会停止后续步骤，并在页面显示段名和错误码。

## 6. 源码导航

| 路径 | 职责 |
| --- | --- |
| `src/letbe/src/vision.cpp`、`target.cpp` | 轮廓、颜色、形状和基础抓点 |
| `src/letbe/src/top_face_refiner.cpp` | 顶面精修与质量门槛 |
| `src/letbe/src/vision_pipeline.cpp` | 坐标解析、实物分配和命令生成 |
| `src/letbe/src/strategy.cpp` | 必选/进阶策略 |
| `src/letbe/src/yaw_candidates.cpp` | 放置语义等价角 |
| `src/letbe/src/joint_transfer_candidates.cpp` | 有限 IK/FK 候选与实时排序 |
| `src/letbe/src/motion_sequence.cpp` | 单步运动状态机 |
| `src/letbe/src/xarm_planning_client.cpp` | IK/FK、关节路径检查和关节运动适配 |
| `src/letbe/src/planner_node.cpp` | 一轮任务编排 |
| `src/letbe/src/move_service_node.cpp` | 单块真机执行和回退边界 |
| `src/letbe/src/calibration_ui_node.cpp` | HTTP 控制面与进程生命周期 |
| `src/letbe/web/calibration_ui` | 浏览器静态资源 |
