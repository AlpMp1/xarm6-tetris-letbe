# 故障排查

先记录页面“最后错误”、终端中第一条 ERROR/WARN、当前配置备份和 annotated 图。后续
重复日志往往只是结果，不是根因。

## 1. 页面打不开

检查启动终端是否仍运行：

```bash
rosnode list | grep calibration_ui_node
ss -ltn | grep 8088
```

确认当前终端 source 了正确工作空间，`rospack find letbe` 指向当前仓库。端口占用时用
`http_port:=8090` 并访问对应端口。

## 2. 相机有 raw、没有 rectified

检查：

```bash
rostopic hz /camera/color/image_raw
rostopic echo -n 1 /camera/color/camera_info
rostopic hz /camera/color/image_rect_color
```

raw 和 camera_info 正常后，在页面点击“启动去畸变图”。namespace 不一致时
`image_proc` 会订阅错 topic，应统一驱动 namespace 和 `camera.color_image_topic`。

## 3. 前端改 IP 后不能连接

- IP 必须是纯 IPv4，例如 `192.168.1.200`，不要带协议或端口。
- 先停止已为另一个 IP 运行的 xArm 驱动，再启动新 IP。
- 主机网卡应与机械臂同网段，先 `ping <robot-ip>`。
- “驱动进程运行”不等于 ready；必须收到新鲜 `/xarm/xarm_states`。
- 切换 IP 后重新确认标定是有意的保护。

## 4. 按 Enter 后机械臂完全不动

按顺序判断：

1. Enter 是否按在获得焦点的 OpenCV 视觉确认窗口，而非终端/浏览器？关闭确认窗口也可。
2. 启动的是“视觉预检运行”或 `vision_only.launch` 吗？这两者是 dry-run，本来不会动。
3. 页面是否显示 xArm ready、标定已确认、顶面精修与 J6 安全通过？
4. 日志是否已经出现 `execution blocked by full-run J6 preflight`？若有，机械臂不动是正确
   行为，查看其前面的具体 step、IK/branch/path 原因。
5. 页面 J6 面板是否显示“开始执行”？连续角或 `joint_ik` 高位转运开启时，Enter 只确认
   视觉并启动预检；必须等 `awaiting_execution` 后点击该按钮。按钮显示“等待整轮预检”
   时不要重复按 Enter。
6. 是否已有旧 runtime 进程或一次性任务已结束？停止后重新启动，不要只对旧窗口按键。

如果“开始执行”是灰色，按按钮文字区分：

- “当前模式预检后自动执行”：两个增强功能都关闭，无需点击；
- “等待整轮预检”：IK/FK 或控制器检查尚未结束；
- “预检失败，不能执行”：本轮已经锁止，修正原因后停止并重启任务；
- “等待任务启动”：没有活动 runtime，或任务已经结束。

## 5. `J6 preflight ... all semantic yaw candidates failed`

这表示该层所有合法方块等价姿态在当前预测关节状态下都未通过，不等同于“解缠代码坏了”。
继续往前找候选拒绝原因：

- `IK failed`：目标姿态/位置不可达或求解服务异常；
- `IK branch jumps at J4` / branch：逆解切换腕部支路，代码拒绝突跳；
- `IK branch reaches the hard J6 limit`：某个连续腕部支路展开后越过硬边界；程序会继续
  尝试其余 IK 重试，只有全部重试都不安全才让该候选失败；
- `candidate leaves the J6 planning corridor`：开启连续角时超出连续角软规划走廊；
- `candidate reaches the J6 hard limit`：达到始终生效的绝对拒绝线；
- `controller rejected ... path`：xArm 路径检查拒绝；
- `robot feedback is stale`：起点状态不可用。

普适处理顺序：确认当前 J6 与反馈 → 检查拍照/抓放姿态和工作区 → 开启连续角与安全解缠
→ 检查形状等价角配置 → 重新规划。不要直接扩大 `max_joint_jump_deg` 或关闭预检。

先找同一轮唯一一条 `J6 preflight timing`。其中 `logical` 是纯等价角搜索，
`kinematic` 是 IK/FK，`controller` 是 xArm only-check；`finalists` 大于 1 表示前面的完整
候选不可行，`motion_checks` 大于 1 通常表示某个关节高位段被回退后重新检查。

随机摆放变化会改变抓取位置和 IK，因此每轮都重新从真实状态做整轮预检；修复目标是找到
完整可执行路径或在抓第一块前明确拒绝，而不是保证任何物理摆法都必然可达。

## 6. 预检反复刷日志但不执行

当前实现对一次任务只允许一次完整预检尝试；预检失败后，后续相机帧会在视觉识别前直接
返回，不会继续占用 CPU 重跑 34 步。修正配置或现场状态后，必须在页面停止并重新启动任务
才能开始新一次预检。若仍看到多轮完整识别与预检，检查是否启动了多个 `planner_node` 或
页面/命令行重复启动：

```bash
rosnode list | grep planner_node
ps -ef | grep '[r]oslaunch letbe full_system.launch'
```

停止重复进程后从页面只启动一次。

## 7. 连续角仍然几块后卡住

- 确认页面“连续角规划”显示开启，而不只是改了未生效的文件。
- 参数保存只对下一次启动生效；停止当前任务后重启。
- 看整轮预检结果是否包含解缠、最大 J6 和完整 34 步，而非旧的逐步局部预检日志。
- 当前 J6 已靠近硬边界时，先在无持物安全高度执行受控回中再开新一轮。
- 如果形状没有合法等价角或 IK 支路不可达，连续角不能创造新的物理解。

## 8. 解缠中途停止

查看是以下哪一项：状态不新鲜、TCP 低于安全高度、控制器拒绝、超时、反馈未到容差或
J6 路径越界。解缠没有“失败后继续抓”的回退；排除原因后重新完整预检。提高速度前先
空载检查到位容差和控制器上限。

## 9. 打开高位关节转运但没感觉更快

先查看每步 `transfer_mode`：

- `cartesian`：当前运行没有加载 `enabled=true, mode=joint_ik`；
- `cartesian_fallback`：预检前已回退，前文日志包含具体原因；
- `joint_ik`：功能生效，再比较 `transfer_motion_sec`。

如果配置在页面改过但当前进程没变，是因为保存提示明确写着“下次启动生效”。停止 runtime
再启动。joint_ik 只优化高位传送段，吸盘等待、下降和抬升不变，所以整轮肉眼差异可能小。

连续角可以关闭，高位 `joint_ik` 仍应独立工作。关闭连续角后如果日志仍报告
`J6 planning corridor`，说明运行的不是包含解耦修复的当前构建；重新编译、source 当前
工作空间并重启任务。若报告 `J6 hard limit`，则是始终生效的绝对边界，不能用关闭连续角
绕过。

当前整轮预检使用 `/xarm/check_motion_path` 保持真实混合执行顺序。若所有步骤都显示
`cartesian_fallback`，检查是否启动了包含该服务的当前 xArm 驱动：

```bash
rosservice list | grep /xarm/check_motion_path
```

### `only_check_result=24`

24 表示控制器判断某一真实运动段超速，不等于 J6 达到硬限位。看错误中的 `segment` 和
对应 `transfer_mode`：

- 关节高位段失败且允许回退：规划器会在吸取前切成笛卡尔高位段并重查；
- 笛卡尔段失败：检查 `move_mvvelo`、`move_mvacc`、半径和目标姿态；
- 空载解缠段失败：检查 `unwind_speed_deg_s` 与 `unwind_acc_deg_s2`；
- 不要用降低另一种原语的速度来处理，也不要关闭预检掩盖错误。

## 10. 识别数量不是 35/托盘不是 140

不要降低正式数量门槛。按[视觉调试顺序](05-vision.md#6-调试顺序)保存完整阶段图：先看
曝光、打光和粗 mask，再看面积/粘连/内码，最后看顶面精修。托盘问题单独看候选数、行数
和最大 grid residual。

## 11. 坐标准但抓放仍偏

- annotated 抓点偏：视觉/参考点问题。
- 图中点准、机器人同向偏：pick transform 或 TCP。
- 只在边缘偏：模型/采样覆盖。
- XY 准但高度错：pick/place Z 模型。
- 运动后才偏：到位容差、机械振动、工件移动或吸盘滑移。

不要用逐步毫米补偿掩盖未定位的系统误差。回到[标定精度判断](04-calibration.md#7-精度判断)。

## 12. 需要提交问题时

提供：提交哈希、ROS/系统版本、是否修改 submodule、脱敏后的 `app.yaml` diff、从第一条
异常开始的日志、dry-run/实机、当前 transfer mode、J6 值、annotated 与对应阶段图。
不要公开机械臂内网拓扑、现场人员信息或不适合上传的原始生产数据。
