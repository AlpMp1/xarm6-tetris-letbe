# 2026-08-08 自动验收结果

## 结论边界

本记录只证明公开工作空间的软件在 ROS Noetic 系统环境中能够从空的
`build/devel` 完整构建，并通过仓库内自动测试。它不证明机械臂实机轨迹、
J6 速度、末端线缆余量、吸盘负载、避障间隙或比赛现场可靠性。

实机验收尚未执行。`transfer_motion.enabled` 因此继续保持 `false`；任何速度
默认值都不能仅凭本记录提高。

## 固定依赖

- 根工程验收提交基线：`75a7f89`（本文档提交前）
- xArm fork：`AlpMp1/xarm_ros`
- xArm commit：`9581812131891da8530bff0c4a04118dbf3720ba`
- Orbbec commit：`51018bd5bb111e6cd6ff583f1625e5f3b57174b1`
- xArm SDK nested submodule：`0bf5bfa45c22b820c6eb4ebf8f350086558258a3`

## 隔离构建环境

机器的交互式 shell 原先叠加了另一个 `/home/lhy/xarm_ws/devel`。直接构建会把
旧工作空间的 `LD_LIBRARY_PATH` 写进 `build/catkin_generated/setup_cached.sh`，
从而使测试误载同名旧版 `libletbe_core.so`。最终验收先把旧产物可恢复地移动到
`/tmp`，并清除所有 ROS/catkin overlay 环境变量，仅以
`/opt/ros/noetic` 为 underlay 重新配置。

最终构建配置输出确认：

```text
Using CMAKE_PREFIX_PATH: /opt/ros/noetic
This workspace overlays: /opt/ros/noetic
```

使用的隔离命令为：

```bash
env -u CMAKE_PREFIX_PATH \
    -u LD_LIBRARY_PATH \
    -u ROS_PACKAGE_PATH \
    -u PKG_CONFIG_PATH \
    -u PYTHONPATH \
    -u ROSLISP_PACKAGE_DIRECTORIES \
    -u LUA_PATH \
    -u LUA_CPATH \
    bash --noprofile --norc -c \
    'source /opt/ros/noetic/setup.bash && catkin_make -j2'
```

从同一隔离环境运行完整测试：

```bash
env -u CMAKE_PREFIX_PATH \
    -u LD_LIBRARY_PATH \
    -u ROS_PACKAGE_PATH \
    -u PKG_CONFIG_PATH \
    -u PYTHONPATH \
    -u ROSLISP_PACKAGE_DIRECTORIES \
    -u LUA_PATH \
    -u LUA_CPATH \
    bash --noprofile --norc -c \
    'source /opt/ros/noetic/setup.bash && source devel/setup.bash && catkin_make run_tests -j2'

catkin_test_results build/test_results
```

权威 XML 汇总：

```text
Summary: 392 tests, 0 errors, 0 failures, 0 skipped
```

隔离环境中的动态库检查确认测试使用当前工作空间产物：

```text
libletbe_core.so => .../.worktrees/j6-joint-transfer/devel/lib/libletbe_core.so
```

完整构建只有上游 xArm MoveIt 代码使用废弃 API 的编译警告，没有编译或链接
错误。

## 其他自动检查

前端静态脚本执行了：

```bash
node --check src/letbe/web/calibration_ui/app.js
node --check src/letbe/web/calibration_ui/run.js
```

两条命令均返回状态 0。浏览器/API 冒烟检查已在功能提交阶段执行；本次干净构建
没有连接真实机械臂，也没有重复需要 ROS master 的交互式冒烟检查。

## 全新克隆与公开远端

从提交后的根仓库执行了完整历史、递归 submodule 克隆（未借用原工作目录中的
对象）：

```bash
clone_tmp="$(mktemp -d)"
git clone --recurse-submodules . "${clone_tmp}/xarm6-tetris-letbe"
git -C "${clone_tmp}/xarm6-tetris-letbe" submodule status --recursive
```

检出结果：

```text
51018bd5bb111e6cd6ff583f1625e5f3b57174b1 src/OrbbecSDK_ROS1
9581812131891da8530bff0c4a04118dbf3720ba src/xarm_ros
0bf5bfa45c22b820c6eb4ebf8f350086558258a3 src/xarm_ros/xarm_sdk/cxx
```

公开根仓库为 <https://github.com/AlpMp1/xarm6-tetris-letbe>。GitHub API 复核时：

- `isPrivate=false`，默认分支为 `main`；
- 项目级 `licenseInfo=null`；
- `src/xarm_ros` 被识别为 submodule，指向上述 fork commit；
- `src/OrbbecSDK_ROS1` 被识别为 submodule，指向上述 Orbbec commit。

公开内容扫描未发现构建目录、旧参考工程、压缩包、比赛原始资料、私钥或实际
访问令牌。扫描到的 `192.168.1.204/.205` 只存在于 IP 校验单元测试和实施计划
示例中，不是保存的现场设备配置。三张必要视觉测试图片已从 `bd/runtime` 迁入
`test/fixtures`；迁移后依赖它们的 20 项测试全部通过。

## 尚未验收

- 可变 IP 在第二台同型号 xArm6 上的连接切换；
- 空载 J6 解缠的 `20/40/60/75/90 deg/s` 速度阶梯；
- 34 步连续角空载十轮运行；
- `joint_ik` 高位关节传送相对 Cartesian 的时间收益；
- 带吸盘、方块和实际线缆的全流程。

这些项目必须按硬件安全阶梯实测并单独记录，不能由单元测试替代。
