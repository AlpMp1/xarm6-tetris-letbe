# 配置说明

主配置文件是 `src/letbe/config/app.yaml`。launch 会把它加载到各节点私有参数空间；
控制页面保存运行参数时先做类型、范围和正式运行约束校验，再原子写入并保留备份。

## 1. 配置优先级与生效时机

一般优先级是：launch 显式参数覆盖 `app.yaml`，其余使用配置文件值。页面启动任务时会把
页面表单写回配置，同时为任务入口、干跑和视觉确认等关键项传 launch 参数。

- 修改配置后，已经运行的 `planner_node` 和 `move_service_node` 不会自动热加载，应停止
  当前任务再启动。
- 相机曝光、增益、机械臂 IP 等驱动参数需要重启对应设备进程。
- 标定拟合结果写回配置后，必须重新运行干跑和低速验证。
- 不建议同时手改文件和在页面保存，否则最后写入者会覆盖前一个结果。

## 2. 公开安全默认值

仓库提交版本有意保持：

```yaml
robot:
  ip_address: ""

j6_control:
  safety_enabled: true

transfer_motion:
  enabled: false
  mode: "cartesian"
  preflight_enabled: true

execution:
  dry_run: true
```

页面启动正式任务会显式使用 `dry_run:=false`，但前提是设备反馈、标定确认、顶面精修和
J6 安全等门槛全部通过。不要为了“让它动”而关闭门槛，应先查看拒绝原因。

## 3. 配置分区

| 分区 | 主要作用 | 改动后重点验证 |
| --- | --- | --- |
| `camera` | 型号、namespace、rectified topic、曝光/增益 | 图像频率、分辨率、矫正图方向 |
| `robot` | IP 记录、namespace、状态超时 | 页面连接状态与真实反馈新鲜度 |
| `vision` | kmeans、阈值、形状分类、顶面精修、35 块门槛 | 离线回放和多帧识别稳定性 |
| `strategy` | 模板、34 步、抓放参考点 | annotated 抓点和干跑命令 |
| `required_strategy` | 必选预计算方案及回退 | 合法性和最终布局 |
| `advanced_strategy` | 进阶搜索预算和回退 | 搜索时间、支撑合法性、满行数 |
| `yaw_continuity` | 抓取 yaw 延续和语义等价角 | 方块最终姿态及累计角 |
| `j6_control` | J6 规划/硬限位/解缠/反馈超时 | 全轮预检和空载实机轨迹 |
| `transfer_motion` | 高位关节传送开关和速度 | IK 分支、实际耗时、整轮可达性 |
| `path_optimization` | 同色实物块分配代价 | 放置顺序不变、路径摘要合理 |
| `calibration` | pick/place XY 变换 | 独立留出点误差与全区域实测 |
| `execution` | 任务入口、干跑、拍照姿态、报告 | 从拍照到停止的完整状态机 |
| `move_service` | 抓放高度、Z 模型、吸盘、轨迹速度 | 单点低速验证、碰撞和吸附可靠性 |

## 4. 设备相关参数

以下参数不能跨设备照抄：

- `calibration.pick_transform` 与 `place_transform`；
- `move_service.pick_z_model` 与 `place_z_model`；
- `execution.standby_pose`、工作区半径、接近/撤离高度；
- 吸盘通道、等待时间和实际速度；
- J6 软件边界与线缆允许累计转角。

仓库中的系数只展示程序所需格式。四组标定流程见[标定说明](04-calibration.md)。

## 5. J6 三个不同概念

`yaw_continuity.enabled` 决定是否优先少转的等价姿态；
`j6_control.auto_unwind_enabled` 决定安全时能否主动回中；
`j6_control.safety_enabled` 决定是否强制硬边界保护。它们不是一个总开关。

页面应提供“连续角功能”的总开关来统一用户意图，但正式运行若配置
`formal_run_requires_safety: true`，仍不允许关闭 J6 硬安全。详细语义见
[运动与 J6](07-motion-and-j6.md)。

## 6. 高位关节传送

启用时应同时满足：

```yaml
transfer_motion:
  enabled: true
  mode: "joint_ik"
  preflight_enabled: true
```

它只替换“抓取抬起后到放置上方”这一高位段，下降、吸取、释放仍走受控直线。速度参数
是期望控制参数，不保证真实节拍一定改善；必须用真实状态和报告比较。整轮预检会把
`joint_ik` 与其余笛卡尔段按实际执行顺序送入同一次混合控制器检查，因此关节速度只作用于
真实关节段，TCP 速度只作用于真实笛卡尔段。

## 7. 修改纪律

1. 一次只改变一类变量并保留可回退版本。
2. 先离线/干跑，再空载、低速、单点，最后整轮。
3. 记录配置提交、相机姿态、曝光、工装位置和测试结果，否则标定数值不可解释。
4. 不提交现场自动生成的备份、原始图片和临时报告；提交最终确认的参数时写清适用设备。
