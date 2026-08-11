# 配置说明

唯一主配置是 `src/letbe/config/app.yaml`。launch 把它加载到节点私有参数空间；控制页面
保存时先在内存中构造完整候选配置、校验，再写入文件并保留备份。

## 1. 生效规则

- launch 显式参数覆盖 YAML；
- 已运行的 `planner_node`、`move_service_node` 不热加载，保存后要停止并重新启动任务；
- 页面修改机械臂 IP 后，需要停止并重新启动 xArm 驱动；
- 标定写回后重新做干跑和低速验证；
- 不要同时手工编辑文件和在页面保存。

仓库发布默认值不直接驱动机械臂：

```yaml
robot:
  ip_address: ""

transfer_motion:
  enabled: false

execution:
  dry_run: true
```

页面“运行必选/进阶任务”会使用实机模式，因此必须先连接、收到新鲜反馈并确认标定。

## 2. 配置分区

| 分区 | 作用 |
| --- | --- |
| `camera` | 驱动、namespace、rectified topic、曝光/增益 |
| `robot` | IP、namespace、连接与状态新鲜度 |
| `vision` | 分割、分类、顶面精修和数量门槛 |
| `strategy`、`required_strategy`、`advanced_strategy` | 模板和拼装算法 |
| `yaw_equivalence` | 各形状允许的放置等价角 |
| `transfer_motion` | 可选高位关节转运及其范围 |
| `path_optimization` | 同色实物分配代价 |
| `calibration` | 取料/放置 XY 变换 |
| `execution` | 任务入口、拍照姿态、干跑和报告 |
| `move_service` | 抓放姿态、Z 模型、吸盘、笛卡尔速度和到位判断 |

## 3. 高位关节转运

这一分区只有一个总开关和七个参数：

```yaml
transfer_motion:
  enabled: false
  preparation_ik_attempts: 3
  joint_speed_deg_s: 80.0
  joint_acc_deg_s2: 180.0
  joint_tolerance_deg: 2.0
  timeout_sec: 12.0
  max_other_joint_jump_deg: 120.0
  max_j6_jump_deg: 180.0
```

语义如下：

- `enabled=false`：完全不做端点 IK 准备，不等待执行授权，使用原笛卡尔高位段；
- `preparation_ik_attempts`：每个放置上方端点的 IK 尝试数，允许 1–5；
- `joint_speed_deg_s`：关节命令速度，上限 120°/s；
- `joint_acc_deg_s2`：关节命令加速度；
- `joint_tolerance_deg`：六关节到位容差，范围 `0 < value <= 5`；即使角度进入容差，控制器未进入空闲态也不会判定到位；
- `timeout_sec`：关节转运到位超时；
- `max_other_joint_jump_deg`：相对抬升后实时状态，J1–J5 各自允许的最大变化；
- `max_j6_jump_deg`：J6 单次最大变化，上限 180°，用于防止选到不必要的整圈表示。

这些跳变阈值是“是否采用快速关节段”的筛选条件，不是全局软件硬限位。应用不再维护
连续角、自动解缠或自定义 J6 硬边界；机械臂自身的关节范围和控制器保护仍然有效。

## 4. 放置等价角

`yaw_equivalence` 只描述方块几何语义。正方形可有 90° 等价，长条和 Z/S 通常有 180°
等价，L/T 不能任意旋转。抓取 yaw 固定来自 `move_service.pick_yaw_rad`，不会继承上一块
的累计角度。关闭高位关节转运不会关闭等价角，因为等价角属于策略/最终占格语义。

## 5. 设备相关参数

以下内容不能跨设备照抄：

- `calibration.pick_transform`、`place_transform`；
- `move_service.pick_z_model`、`place_z_model`；
- `execution.standby_pose`、接近高度和工作区位置；
- 吸盘通道、延时、笛卡尔速度；
- 关节转运速度、加速度与跳变阈值。

仓库系数只展示格式。更换机械臂、相机安装或工装后，应重新完成四组标定。

## 6. 调参纪律

1. 一次只改一类变量并提交可回退版本；
2. 先干跑，再空载低速、单点，最后多组随机摆放整轮；
3. 提速时先保留 `joint_speed_deg_s: 80`，确认振动、线缆和到位稳定后小幅上调；
4. `max_j6_jump_deg` 不建议超过 180，扩大它不会让电机更快，只会允许更长的腕部路径；
5. 记录配置提交、设备安装、实测时间、失败段和 `transfer_mode`。
