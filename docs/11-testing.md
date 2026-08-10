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
- yaw 等价候选、快速语义搜索、自适应 J6 路径、IK 腕部分支连续性；
- 混合控制器路径的原语顺序、速度单位和关节转运定点回退；
- 运动段状态机、到位监控、xArm 服务返回和预检单次触发；
- 前端 J6 控件、运行状态 JSON、工作空间继承；
- MIT、维护者、安全默认值和无开发机绝对路径的公开仓库契约。

测试中的假 xArm 服务只验证程序决策，不表示真实厂商控制器一定接受现场路径。

## 3. 前端静态检查

```bash
node --check src/letbe/web/calibration_ui/app.js
node --check src/letbe/web/calibration_ui/run.js
```

检查 launch 能解析且只列节点、不启动进程：

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch --nodes letbe calibration_ui.launch
```

预期包含 `/calibration_ui_node`。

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
次序不变、同色分配无重复。干跑不会创建真实抓放客户端，因此不能验证 J6 实机 IK 与
控制器路径服务。

## 6. 实机验收层级

自动测试通过后仍按[安全说明的分级验收](09-safety.md#3-第一次上机的分级验收)执行。
每一级记录：提交哈希、配置备份、设备/工装状态、成功率、最大偏差、J6 最大值、错误码和
真实耗时。

对 joint_ik 或速度改动，必须至少对比：

- `transfer_mode` 是否真实为 `joint_ik`；
- `transfer_motion_sec` 与整轮耗时；
- 最大 J6、总 J6 行程、解缠/回退次数；
- 控制器拒绝、超时、振动、线缆和吸盘负载。

J6/高位转运的真机顺序固定为：

1. 确认 `/xarm/check_cartesian_path`、`/xarm/check_joint_path` 和
   `/xarm/check_motion_path` 存在，分别用一条安全样例验证 only-check 后仍能正常运动。
2. 连续角开启、吸盘关闭，生成一轮 34 步计划，记录 `J6 preflight timing`；正常目标
   2–5 秒，复杂目标 10 秒以内。
3. 连续角关闭、高位关节转运开启，确认原始语义计划优先，且不再因把笛卡尔路径误套
   关节速度而出现首步 code 24。
4. 空载执行少量步骤，再以保守速度带块执行少量步骤。
5. 完整 34 步后更换多组随机摆放重复，记录最大 J6、回退、解缠和耗时。

在第 5 步完成前，只能称为软件构建和离线逻辑已验证，不能称为真机整轮已验证。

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
