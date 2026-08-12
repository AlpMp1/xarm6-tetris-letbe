# 测试与验收

自动测试验证算法、配置和控制状态机，不控制真实机械臂。实机安全与精度必须另外分级验收。

## 1. 全量构建与测试

在仓库根目录：

```bash
source /opt/ros/noetic/setup.bash
catkin_make -DCATKIN_ENABLE_TESTING=ON -j2
source devel/setup.bash
catkin_make run_tests -j2
catkin_test_results build/test_results
```

最后一行必须是 0 errors、0 failures。测试数量会随实现演进，是否通过应以本次
`catkin_test_results` 为准，不以文档中的历史数字判断。

若当前 shell 曾 source 其他 catkin 工作空间并造成包串用，开一个新终端，或在受控环境
中清除 ROS/catkin 路径变量后仅 source `/opt/ros/noetic/setup.bash` 再构建。

## 2. 测试覆盖重点

- 视觉轮廓、顶面精修、配置门槛和报告 IO；
- affine/homography/Z 拟合、标定会话和配置写回；
- 必选预计算策略、参考点和视觉托盘放置；
- yaw 等价候选、有限端点 IK/FK、实时关节候选筛选和排序；
- 高位关节转运总开关、速度单位、控制器检查和笛卡尔回退；
- 运动段状态机、到位监控、xArm 服务返回和单轮执行授权；
- 前端转运控件、运行状态 JSON、工作空间继承；
- MIT、维护者、安全默认值和无开发机绝对路径的公开仓库契约。

测试中的假 xArm 服务只验证程序决策，不表示真实厂商控制器一定接受现场路径。

## 3. 前端静态检查

```bash
node --check src/letbe/web/calibration_ui/app.js
node --check src/letbe/web/calibration_ui/run.js
node --check src/letbe/web/block_dataset_capture/app.js
```

检查 launch 能解析且只列节点、不启动进程：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch --nodes letbe calibration_ui.launch
```

预期包含 `/calibration_ui_node`。

数据采集入口的安全启动保护和 launch 图：

```bash
bash src/letbe/test/test_block_dataset_camera_guard.sh \
  src/letbe/scripts/block_dataset_camera_guard.sh
roslaunch --nodes letbe block_dataset_capture.launch
```

## 4. 离线视觉验证

视觉改动至少验证：

1. 单元测试 fixtures；
2. 同一现场三轮、每轮五张静态图，确认不是重复帧；
3. 每帧 35 个目标、身份一致、顶面全部成功；
4. 抓点跨帧抖动、短边归一化抖动和距顶面边缘比例；
5. 困难光照、边缘位置、相邻块和所有方向。

`tools/analyze_live_hsv_session.py` 可汇总上述现场回放数据，使用方法见
[开发工具](development-tools.md)。

## 5. 干跑验收

通过页面“视觉预检运行”或：

```bash
roslaunch letbe vision_only.launch
```

检查：35/35、视觉托盘 140/140、34 个命令、所有数值有限、棋盘点/机器人点合理、策略
次序不变、同色分配无重复。干跑不会创建真实抓放客户端，因此不能验证实机 IK/FK、
关节路径检查或运动。

## 6. 实机验收层级

自动测试通过后仍按[安全说明的分级验收](09-safety.md#3-真机分级验收)执行。
每一级记录：提交哈希、配置备份、设备/工装状态、成功率、最大偏差、J6 最大值、错误码和
真实耗时。

对 `joint_blended` 或速度改动，必须至少对比：

- `transfer_mode` 是否真实为 `joint_blended`；
- `transfer_motion_sec` 与整轮耗时；
- 最大 J6、单步 J6 变化和笛卡尔回退次数；
- 控制器拒绝、超时、振动、线缆和吸盘负载。

高位关节转运的真机顺序固定为：

1. 确认 `/xarm/solve_ik`、`/xarm/solve_fk`、`/xarm/check_joint_path` 和
   `/xarm/move_jointb`、`/xarm/move_lineb`、`/xarm/set_state` 存在；
2. 总开关关闭跑基线，确认 Enter 后无 IK 准备、无授权等待；
3. 总开关开启、吸盘关闭、40°/s，确认有限准备后按钮可授权；
4. 空载执行少量步骤，核对 `joint_blended` 与 `cartesian_fallback` 都能到达最终接触点；
5. 以 60、80°/s 阶梯验证，再带块执行少量步骤；
6. 完整 34 步后更换多组随机摆放，记录准备时间、回退、最大单步 J6 和整轮耗时。

低速空载阶段还要分别注入路径检查不可用、`move_jointb` 拒绝、反馈中断和到位超时；确认
命令提交前故障会走笛卡尔回退，命令可能提交后的故障会请求 `set_state=4`，并且吸盘输出
不会被自动关闭。

在第 6 步完成前，只能称为软件构建和离线逻辑已验证，不能称为真机整轮已验证。

## 7. 独立克隆验证

发布前在临时目录验证仓库没有依赖本机未提交文件：

```bash
git clone --recurse-submodules <repository-url> <temporary-directory>
cd <temporary-directory>
source /opt/ros/noetic/setup.bash
catkin_make -DCATKIN_ENABLE_TESTING=ON -j2
source devel/setup.bash
catkin_make run_tests -j2
catkin_test_results build/test_results
```

独立克隆是发现漏提交 submodule、数据、launch、网页资源和硬编码路径的最终检查。
