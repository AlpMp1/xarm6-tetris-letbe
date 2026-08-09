# 前端子进程工作空间继承修复设计

## 问题

`calibration_ui_node` 本身可以从任意 Catkin 工作空间启动，但它在启动相机、图像校正、xArm 驱动和完整运行节点时，会固定执行：

```text
cd /home/lhy/xarm_ws && source devel/setup.bash
```

因此，从功能分支工作树启动的新前端仍会拉起主工作空间中的旧二进制。新配置文件可以被写入并传给旧节点，但旧节点无法执行新增的 J6 连续角、FK/IK 校验和高位关节转运功能。

## 目标

- 前端启动的所有 ROS 子进程继承前端自身的 ROS 环境。
- 不在子进程命令中重新加载另一个工作空间。
- 从主工作空间启动时全部使用主工作空间；从 Git 工作树启动时全部使用该工作树。
- 保留现有相机、图像校正、机械臂和完整运行的操作方式。
- 不修改运行参数及用户当前未提交的 `app.yaml`。

## 方案

删除四类子进程命令前面的 `cd <workspace_root> && source devel/setup.bash &&`，直接执行对应的 `roslaunch` 或 `rosrun` 命令。子进程使用非登录模式 `bash -c`，避免登录 Shell 启动文件再次加载其他工作空间。ROS 子进程天然继承父进程的 `ROS_PACKAGE_PATH`、`CMAKE_PREFIX_PATH`、`PYTHONPATH` 和 `LD_LIBRARY_PATH`，因此包解析和动态库加载将与前端启动环境保持一致。

`workspace_root` 启动参数不再参与子进程选择。为避免扩大本次修复范围，可以暂时保留该参数的解析兼容旧启动命令，但不得再用它覆盖子进程环境。

## 启动数据流

```text
终端 source <目标工作空间>/devel/setup.bash
  -> roslaunch letbe calibration_ui.launch
  -> calibration_ui_node 继承目标工作空间环境
  -> camera / image_proc / xarm driver / full_system 继续继承相同环境
  -> planner、move_service 与驱动来自同一工作空间
```

## 错误处理与可观察性

- 保留现有 `StartProcess` 启动失败处理。
- 前端初始化时记录当前 `letbe` 包解析路径和关键 ROS 环境路径，方便现场确认实际来源。
- 验收时检查进程可执行文件路径，以及 `/xarm/solve_ik`、`/xarm/solve_fk`、`/xarm/check_joint_path` 服务是否来自新版驱动。

## 测试

1. 先增加回归测试，证明生成的 ROS 子进程命令不能包含工作空间切换或 `source devel/setup.bash`。
2. 修改实现后运行该回归测试。
3. 编译工作空间并运行 `letbe` 完整测试集。
4. 从工作树启动前端，验证前端、规划器、运动节点和驱动的可执行文件路径都位于同一工作树。
5. 启动机械臂驱动后验证三个规划服务存在；再将 `transfer_motion.mode` 设为 `joint_ik` 做硬件测试。

## 最终启动命令

修复完成后的统一启动入口为：

```bash
cd /home/lhy/xarm_ws/.worktrees/j6-joint-transfer && source /opt/ros/noetic/setup.bash && source devel/setup.bash && roslaunch letbe calibration_ui.launch
```

这条命令只选择一次工作空间，之后不允许前端内部切换到其他工作空间。
