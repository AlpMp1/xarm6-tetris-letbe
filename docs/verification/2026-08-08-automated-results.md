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

## 2026-08-09 IK 分支连续性修复增量验收

本次增量基于公开根提交 `36e5a7c`（本段证据提交前）和 xArm fork 提交
`e822f1723470e2c485d90d31f436bf8a0fa0fc11`。新增内容包括只读
`/xarm/solve_fk`、严格 FK 客户端、无种子 IK 的有界重试，以及全程预检和可选
`joint_ik` 端点的统一接入。

清除 ROS/catkin overlay 环境变量后的完整构建和测试再次执行成功：

```text
Summary: 430 tests, 0 errors, 0 failures, 0 skipped
```

前端两个 JavaScript 文件的 `node --check` 均返回0。`git diff --check` 无错误；
唯一保留的工作树改动仍是用户自己的 `src/letbe/config/app.yaml` 数字格式变化，
它不在任何提交中。

实机只读验证发现并纠正了设计过程中的重要假设：人工
`J4+180°、J5取反、J6+180°` 候选会造成约116.8 mm位置偏差，因此最终代码完全
不做关节代数改写。对失败目标100次 IK 查询得到20次坏分支，最长连续坏分支3次；
实际有界回放在第3次取得完整连续解，控制器 FK 最大误差为：

```text
XYZ:      0.000020142 mm
rotation: 0.000006011 deg
```

详细原始/选择关节和安全状态见
`docs/verification/2026-08-09-wrist-branch-replay.md`。回放没有调用运动、使能、清错、
吸盘或 IO 服务。

公开远端复验结果：

```text
root:       36e5a7c0e78b8dd3d615e9d46b9f9e8fcb5b0fb1
Orbbec:     51018bd5bb111e6cd6ff583f1625e5f3b57174b1
xarm_ros:   e822f1723470e2c485d90d31f436bf8a0fa0fc11
```

全新 GitHub 克隆中存在 `SolveFK.srv`、连续分支解析器和10次总尝试上限，根仓库及
两个子模块工作树无改动。该证据仍不等价于机械臂完整34步实机验收；下一阶段必须
从工作区清空、急停可达、吸盘空载和线缆余量可见的低速阶梯开始。
