# 故障排查

先记录：当前提交、配置备份、页面模式、完整错误行、步骤、运动段、`carrying`、
`transfer_mode` 和机械臂状态。不要只截最后一句日志。

## 1. 前端打不开或设备按钮无效

确认启动终端逐行执行过：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

再检查 8088 端口、浏览器地址、页面日志和 ROS master。控制页不会自行 source 另一个
工作空间。

## 2. 改 IP 后仍连接旧机械臂

配置只在进程启动时读取。停止 xArm 驱动，修改页面 IP，再启动 xArm。用
`rosparam get` 和页面 `requested_ip` 核对。若已连接新机械臂，必须重新确认标定；相机或
工装相对位置变化时重新标定。

## 3. Enter 后机械臂不动

依次判断：

1. 是否运行“视觉预检运行”或 `vision_only.launch`；它们是干跑；
2. 视觉窗口是否真的收到 Enter，而不是终端窗口；
3. 页面是否显示 xArm `ready`、状态新鲜且标定已确认；
4. 高位关节转运是否开启；开启时准备完成后还要点击“开始执行”；
5. 页面是否仍显示“等待高位转运准备”；正常准备是有限的，查看 IK/FK 计数；
6. 是否已有旧任务进程占用 `/letbe/move_once`；先停止当前运行再重启。

高位关节转运关闭时不应出现 IK 准备或等待授权。如果仍看到旧日志
`J6 preflight`、`unwind`、`planning corridor`，说明启动的是旧构建或旧进程：停止所有
任务，重新编译并 source 当前工作空间。

## 4. 开启转运后准备慢

准备上限为：

```text
任务步数 × preparation_ik_attempts
```

必选 34 步、默认 3 次时最多 102 次 IK；没有全路径采样或无限搜索。求解器重复返回同一分支时会提前停止本步重试。先把尝试次数改为 1 比较耗时。若仍达到几十秒，检查 `/xarm/solve_ik`、`/xarm/solve_fk` 单次响应时间、网络、
控制器负载以及是否同时启动多个任务进程。

## 5. 开启转运但看起来和原来一样

查看每步 `transfer_mode`：

- `joint_blended` 才表示该步走了关节高位与放置下降融合轨迹；
- `cartesian_fallback` 表示走原笛卡尔段。

常见回退原因：端点 IK 为空、FK 不一致、抬升后反馈过期、机械臂非空闲、关节跳变过大、
`/xarm/check_joint_path` 不存在、固件版本不支持或控制器拒绝。日志会在关节命令发出前写明
原因。随机摆放不同，每步实际模式不同是正常的。

## 6. `/xarm/check_joint_path` 不存在

当前工程依赖仓库所带 xArm ROS submodule 中的扩展服务。确认 submodule 完整、重新编译
xarm 驱动，并检查：

```bash
rosservice list | grep check_joint_path
rossrv show xarm_msgs/CheckJointPath
```

服务不可用不会阻断整轮，会让相关步骤回退笛卡尔；但前端状态应明确显示回退。

## 7. 关节路径检查被拒绝

记录 `ret`、`only_check_result` 和候选序号。先降低 `joint_speed_deg_s` 和加速度，再检查
实时起点、目标是否接近奇异姿态。不要直接扩大 `max_other_joint_jump_deg` 或
`max_j6_jump_deg`；这两个参数控制候选跨度，不解决超速或奇异问题。

控制器检查请求包含两个 waypoint：抬升后的实时六关节状态和候选目标，避免用任务开始时
的预测起点检查。

## 8. 关节命令发出后停住

若 `transfer_mode=joint_blended` 且错误发生在 `move_jointb` 被接受后，程序不会改发笛卡尔轨迹，
因为此时方块正在被吸住且机械臂可能已离开起点。页面应显示 `carrying=true` 并保持吸盘。
执行器会请求 `/xarm/set_state=4`。日志出现 `controller stop state accepted` 表示控制器接受了停止请求；出现 `STOP REQUEST FAILED` 时不能依赖软件停机，应立即人工急停。之后先确认方块和机械臂位置，再清错或移动。

## 9. J6 仍慢

确认实际模式是 `joint_blended`，并记录 `transfer_motion_sec`。如果是 `cartesian_fallback`，提高
关节速度没有作用。如果已经是 `joint_blended`，整段速度仍由六关节中耗时最长者、控制器限速、
加速度和到位稳定样本共同决定；J6 不是独立时间项。

默认为 80°/s。首次空载验收仍建议从 40°/s 开始，再逐级比较 60、80°/s，保持同一摆放和
其他配置不变。120°/s 是配置上限，不是推荐起点。

## 10. 视觉识别不稳定

先固定曝光、增益、拍照姿态和打光；保存失败帧并用回放工具复现。区分粗分割失败、颜色
分类失败和顶面精修失败。不要在同一轮同时调整 HSV、形态学、面积和标定。

顶面精修说明见[视觉](05-vision.md)，离线命令见[测试](11-testing.md)。

## 11. 抓点准但吸取/放置高度不对

XY 与 Z 是独立模型。检查取料和放置 Z 标定、方块厚度、吸盘压缩量、工装是否移动。
不要用 XY 平移补偿 Z 问题。

## 12. 回零按钮不可用

任务进程运行时回零按钮会禁用，避免与抓放并发。先确认未持物并停止当前运行。机械臂未
连接或状态不新鲜时也不会开放回零。
