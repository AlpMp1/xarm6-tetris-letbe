# 公开仓库整体文档重构设计

日期：2026-08-09

## 1. 目标

把 `xarm6-tetris-letbe` 整理成面向外部使用者的完整开源工程。第一次接触项目的
读者应当能够理解系统边界、递归克隆并编译工作空间、通过一个前端入口完成日常
操作，并按明确顺序完成标定、视觉验证、策略干跑和实机验收。

最终文档描述当前工程本身，不以“从旧工程改了什么”或“本轮优化了什么”为主线。
开发过程、阶段性实施计划和过期验证记录不进入最终公开文档导航。

## 2. 已核实的仓库状态

公开根提交 `d16925921cc58b6c622bc0886a94e4bbf82d66be` 已通过独立验证：

- 从 `https://github.com/AlpMp1/xarm6-tetris-letbe.git` 递归克隆成功；
- `src/OrbbecSDK_ROS1` 固定在
  `51018bd5bb111e6cd6ff583f1625e5f3b57174b1`；
- `src/xarm_ros` 固定在
  `e822f1723470e2c485d90d31f436bf8a0fa0fc11`；
- 嵌套 xArm C++ SDK 固定在
  `0bf5bfa45c22b820c6eb4ebf8f350086558258a3`；
- 在 Ubuntu 20.04、ROS Noetic 和当前机器已安装的系统依赖下，从空的
  `build/devel` 构建成功；
- 完整自动测试结果为 476 项、0 错误、0 失败、0 跳过。

因此当前主要问题不是缺少可编译源码，而是公开交付边界、文档结构、许可证和少量
可移植性细节没有形成统一整体。

## 3. 项目定位与许可证

项目定位为开源复用型仓库。根目录新增标准 MIT License，并保持
`src/letbe/package.xml` 的许可证字段与之相符。维护者字段固定为公开仓库身份
`AlpMp1 <AlpMp1@users.noreply.github.com>`，不能继续保留
`maintainer@example.com`，也不读取或公开本机 Git 邮箱。

第三方子模块继续遵循各自上游许可证。根 README 必须明确区分项目本体许可证与
第三方依赖许可证。

## 4. 目标读者和语言

主要读者是希望在自己的 xArm6、Orbbec Gemini 335、Ubuntu 20.04 和 ROS Noetic
环境中理解、复现或继续开发本项目的人。

详细文档以中文为唯一权威版本。根 README 提供一段简短英文摘要，说明项目用途、
平台和中文文档入口；不维护两套完整且容易漂移的中英文教程。

## 5. 真实系统边界

文档必须基于现有源码、launch、配置和 ROS 接口，不另写一套理想化架构。

相机物理安装在机械臂末端，但正式识别发生在固定的拍照姿态。工程采用“末端安装
相机、固定视角进行平面标定和识别”的运行方式，不是运动中的视觉伺服。

系统按以下职责划分：

1. `calibration_ui_node` 提供 Web 前端、运行状态、配置读写和受控子进程管理；
2. Orbbec 驱动发布 raw 彩色图和 `camera_info`，`image_proc` 发布 rectified 彩色图；
3. xArm ROS 驱动提供机械臂状态、直线/关节运动、IK、FK 和路径检查接口；
4. `planner_node` 完成视觉、坐标变换、策略、路径排序、J6 全轮规划和执行调度；
5. `move_service_node` 把单步目标展开为抓取、吸附、高位传送、放置和释放动作；
6. `app.yaml` 是相机、视觉、策略、标定、执行、J6 与运动参数的统一运行配置。

四个业务层的边界必须明确：

- 标定层把图像像素或托盘坐标映射到机械臂坐标；
- 视觉层输出块类型、顶面抓点、方向角和托盘点阵；
- 策略层输出放置顺序、棋盘位置和目标姿态，不直接控制机械臂；
- 控制层构造并执行轨迹，处理吸盘、到位反馈、J6 安全和失败停止。

## 6. 主操作入口

根 README 和运行文档必须把以下命令作为日常主入口：

```bash
cd <workspace>
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

启动后使用：

```text
http://localhost:8088/run.html
```

前端覆盖相机启动、rectified 启动、机械臂 IP 启动、状态检查、拍照姿态、参数编辑、
必选任务和进阶任务。文档不能暗示执行启动命令后机械臂会自动运动；真实顺序是：

1. 启动前端服务；
2. 在页面内启动并检查相机、rectified 和 xArm；
3. 确认 IP、图像、状态、标定和安全开关；
4. 选择必选或进阶任务；
5. 检查视觉确认窗口；
6. 明确确认后才进入规划和抓放执行。

相机、`image_proc`、xArm server 和后端节点的手工命令保留在排障文档，不作为普通
用户的首要运行方式。

## 7. 最终文档结构

```text
README.md
LICENSE
docs/
├── 01-installation.md
├── 02-architecture.md
├── 03-configuration.md
├── 04-calibration.md
├── 05-vision.md
├── 06-strategy.md
├── 07-motion-and-j6.md
├── 08-operation.md
├── 09-safety.md
├── 10-troubleshooting.md
├── 11-testing.md
└── development-tools.md
```

各文件职责如下：

- `README.md`：项目定位、能力边界、硬件/软件环境、架构摘要、快速安装、单一前端
  入口、最短安全操作路径和完整文档导航；
- `01-installation.md`：系统依赖、递归克隆、子模块、编译、环境加载和首次检查；
- `02-architecture.md`：节点职责、数据流、topic/service 关系和四层业务边界；
- `03-configuration.md`：按 `app.yaml` 的真实分组解释参数、默认值和修改生效方式；
- `04-calibration.md`：取料 XY、放置 XY、取料 Z、放置 Z 的采集、拟合、回填和验收；
- `05-vision.md`：35 块门槛、形状/内码、顶面精修、托盘点阵、抓点和方向定义；
- `06-strategy.md`：必选/进阶模式、35 输入与 34 步输出、路径优化和策略失败语义；
- `07-motion-and-j6.md`：单步抓放状态机、到位反馈、连续角、等价角、解缠、高位
  关节传送和配置开关；
- `08-operation.md`：前端主入口、页面操作顺序、必选/进阶流程、状态和停止方式；
- `09-safety.md`：IP/反馈门槛、dry-run、J6 软硬边界、线缆余量、急停和速度阶梯；
- `10-troubleshooting.md`：按用户观察到的现象组织诊断顺序和命令；
- `11-testing.md`：可重复的构建/测试命令、当前结果和自动测试/实机验收边界；
- `development-tools.md`：标定工具、视觉报告和速度实验工具的用途与索引。

`src/letbe/README.md` 只保留 ROS 包职责、主要节点/launch、目录索引和根文档链接，
不再复制完整安装与运行教程。

## 8. 旧文档迁移

有效知识先迁移，再删除重复文件：

- `src/letbe/COMMON_COMMANDS.md` 和 `src/letbe/DEBUG_COMMANDS.md` 的有效命令分别进入
  安装、运行和排障文档；迁移后删除原文件；
- `src/letbe/bd/*.md` 中的标定、参考点和顶面调参知识进入标定、视觉、策略和排障
  文档；`src/letbe/bd/README.md` 改成工具/模板/运行数据目录的简短索引；
- `src/letbe/speed_report/README.md` 与 `src/letbe/vision_report/README.md` 只保留工具
  特有的输入、输出、参数和产物说明，不重复安装或正式运行主流程；
- `src/letbe/vision_report_images/README.md` 只解释该运行输出目录；
- `docs/superpowers/`、`src/docs/superpowers/` 和最终实施完成后本设计文件从当前版本
  移除，内容继续存在于 Git 历史；
- `docs/verification/` 的按日期旧报告从当前版本移除，仍然有效且能复现的结论进入
  `docs/11-testing.md`。

## 9. 公共配置策略

公开 `src/letbe/config/app.yaml` 保持完整功能字段，但使用安全默认值：

- `robot.ip_address` 为空；
- `execution.dry_run` 为 `true`；
- `j6_control.safety_enabled` 为 `true`；
- `j6_control.continuity_enabled` 和硬限保护的关系准确说明；
- `transfer_motion.enabled` 为 `false`；
- `transfer_motion.preflight_enabled` 为 `true`；
- 设备相关标定系数明确标为当前设备示例基线；
- 不把功能工作区中启用 `joint_ik`、关闭预检和提高速度的未提交现场参数作为公共
  默认值。

运行所需字段都在仓库中。标定过程生成的图片、CSV、日志和报告继续忽略，因为它们
是设备/会话数据，不是跨设备通用源码。仓库保留 CSV 模板、生成工具和把新结果写回
配置的完整流程。

## 10. 工程卫生修正

文档重构允许同步处理直接影响公开复用的少量问题：

- 添加 MIT `LICENSE` 并统一根 README 与 `package.xml`；
- 清除项目本体中的 `/home/lhy/xarm_ws` 运行默认值，改用 ROS 包路径、工作空间推导
  或 `/tmp`；
- 删除 `app.yaml` 的重复键、重复注释和“旧工程”“Re5”“第一版”等历史叙述；
- 把源文件中只作为兜底的硬编码 Web/配置路径改为可移植默认值，且保持 launch 参数
  优先覆盖；
- 不改视觉、策略、标定数学或机械臂运动语义；
- 不覆盖 `.worktrees/j6-joint-transfer` 中用户未提交的 `app.yaml`。

## 11. 排障组织

排障按现象组织，至少覆盖：

- 前端页面打不开；
- 页面填写 IP 后 xArm 无法连接；
- raw 图存在但 rectified 图不存在；
- 识别数量不是 35；
- 按 Enter 后机械臂不动；
- J6 全轮预检失败；
- 自动解缠触发、失败或接近硬边界；
- `joint_ik` 已开启但没有明显提速；
- XY 抓点准确但吸取/放置高度错误；
- 配置已保存但运行节点仍使用旧值。

每个条目使用“现象 → 首先检查 → 命令/页面状态 → 可能原因 → 允许的修复 → 禁止
绕过的安全门槛”的固定结构。

## 12. 验证

实现后必须运行：

```bash
catkin_make -DCATKIN_ENABLE_TESTING=ON -j2
catkin_make run_tests -j2
catkin_test_results build/test_results
node --check src/letbe/web/calibration_ui/app.js
node --check src/letbe/web/calibration_ui/run.js
```

还必须完成以下静态检查：

- Markdown 相对链接存在且大小写正确；
- 项目本体文档和配置没有 `/home/lhy/xarm_ws` 残留；
- 正式使用文档没有开发过程、旧工程迁移或过期提交叙述；
- 根许可证、README、`package.xml` 和第三方许可证说明一致；
- `.gitmodules` 与递归子模块状态完整；
- 主启动命令能解析并启动前端服务；
- 默认配置不主动触发实机运动。

最终从公开形式的独立递归克隆再次构建和运行自动测试。自动验证不调用真实机械臂
运动、吸盘或 IO；实机轨迹、J6 速度、线缆余量、负载和工作空间间隙必须继续作为
单独的物理验收项目。

## 13. 非目标

本轮不重写视觉、策略、标定算法或运动控制；不引入 MkDocs、Doxygen 或新的文档
构建依赖；不把前端改成新的 UI 框架；不发布现场原始标定数据；不把安全开关默认
改成激进实机值。
