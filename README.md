# xarm6-tetris-letbe

这是面向单臂组俄罗斯方块任务的 ROS1 Noetic 后端工程，主功能包位于
`src/letbe`。工程使用 xArm6、Orbbec Gemini 335 和现有的标定、视觉、策略及
抓放流程。

克隆时必须递归取得固定版本的 `xarm_ros` 和 `OrbbecSDK_ROS1`：

```bash
git clone --recurse-submodules https://github.com/AlpMp1/xarm6-tetris-letbe.git
cd xarm6-tetris-letbe
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

如果已经使用普通 `git clone`，可在仓库根目录补执行
`git submodule update --init --recursive`。随后启动现有 letbe 控制页面。

机械臂运动只有在输入合法 IP、驱动启动并收到新鲜的
`/xarm/xarm_states` 反馈后才允许进入就绪状态。仓库内的标定值只是当前设备
的起点；更换机械臂、相机安装位置或工作台后必须重新确认标定。

关节空间传送属于可选加速功能。在完成空载路径检查和逐级速度试验以前，它
保持关闭；J6 软件安全保护保持开启。

自动构建与测试结果见
[`docs/verification/2026-08-08-automated-results.md`](docs/verification/2026-08-08-automated-results.md)。
该结果不能替代机械臂、线缆、负载和真实工作空间的实机验收。

本仓库暂不提供项目级开源许可证，也不主动授予复制、修改或再分发权限。
第三方 submodule 仍分别遵循其上游项目许可证。
