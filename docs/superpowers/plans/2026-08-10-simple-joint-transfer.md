# 简化高位关节转运实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 删除连续角与全局 J6 预检，让关闭总开关时恢复原始笛卡尔执行；开启时以有限端点 IK、实时关节检查和自动笛卡尔回退稳定实现高速六关节并行转运。

**Architecture:** 正式执行只保留两条路由：全笛卡尔直通，或端点候选准备后等待一次授权。新的纯 C++ 候选模块负责有限 IK/FK 准备与实时最近关节解选择，`move_service_node` 在取料抬升后的真实状态下调用控制器关节路径检查；任何尚未发出关节命令的失败都回退为原有笛卡尔高位段。

**Tech Stack:** ROS Noetic、Catkin、C++17、xArm ROS services、HTML/CSS/原生 JavaScript、GoogleTest、Node.js。

## Global Constraints

- `transfer_motion/enabled` 是唯一总开关；关闭时不得调用 IK/FK 准备、J6 搜索、控制器预检或执行授权等待。
- 开启时每一步最多调用 `preparation_ik_attempts` 次 IK，只准备放置上方端点。
- 快速转运不可用只能使当前步骤回退笛卡尔，不能使整轮准备失败。
- 自动回退与实时关节路径检查固定启用，不暴露关闭入口。
- 删除机械连续角、自动解缠、自定义 J6 `±180°` 监控；保留 xArm 自身 `[-2π, 2π]` 目标范围和控制器保护。
- 保留形状允许的放置 yaw 等价角；抓取 yaw 恢复固定的 `move_service/pick_yaw_rad`。
- 默认关节速度 `80°/s`，配置上限 `120°/s`。
- 不启动或驱动真机；软件验证后由操作者分级做空载、少块和完整一轮测试。
- 当前 `src/letbe/config/app.yaml` 是操作者现场配置，迁移时保留其高位转运开关意图，不恢复旧 J6 字段。

---

## 文件结构

- 新建 `include/letbe/joint_transfer_candidates.h`：候选准备和实时选择的公开数据结构与纯函数。
- 新建 `src/joint_transfer_candidates.cpp`：有限 IK/FK、去重、J6 最近等价表示、跳变过滤和排序。
- 新建 `test/test_joint_transfer_candidates.cpp`：纯算法回归测试。
- 修改 `types.h`、`Move_once.srv`、`motion_sequence.*`：传递多个候选，并让高位段使用单一“关节或笛卡尔回退”边界。
- 修改 `planner_node.cpp`：用确定性端点准备替换 `PreflightRun()`，关闭总开关时直接执行。
- 修改 `move_service_node.cpp`：从实时抬升状态选择候选、检查关节路径、执行或回退。
- 修改 `runtime_config.*`、`runtime_config_writer.*`、`app.yaml`：收敛配置并迁移反馈时效参数。
- 修改 `calibration_ui_node.cpp`、`run.html`、`run.js`、`styles.css`：只显示高位转运总开关、参数、准备统计和开始按钮。
- 删除正式链路不再使用的 J6 连续规划源文件、头文件和测试，并从 `CMakeLists.txt` 移除。
- 重写 `docs/02-architecture.md`、`docs/07-motion-and-j6.md`、`docs/08-operation.md`、`docs/10-troubleshooting.md` 的当前工程说明。

---

### Task 1: 收敛配置与固定抓取 yaw

**Files:**
- Modify: `src/letbe/include/letbe/runtime_config.h`
- Modify: `src/letbe/src/runtime_config.cpp`
- Modify: `src/letbe/include/letbe/types.h`
- Modify: `src/letbe/src/yaw_candidates.cpp`
- Modify: `src/letbe/src/vision_pipeline.cpp`
- Modify: `src/letbe/src/speed_report_compare_node.cpp`
- Modify: `src/letbe/speed_report/README.md`
- Delete: `src/letbe/test/test_j6_runtime_config.cpp`
- Create: `src/letbe/test/test_transfer_runtime_config.cpp`
- Modify: `src/letbe/test/test_yaw_candidates.cpp`
- Modify: `src/letbe/test/test_vision_execution_gate.cpp`

**Interfaces:**
- Produces: `TransferMotionConfig { enabled, preparation_ik_attempts, joint_speed_deg_s, joint_acc_deg_s2, joint_tolerance_deg, timeout_sec, max_other_joint_jump_deg, max_j6_jump_deg }`。
- Produces: `MoveServiceConfig::feedback_timeout_sec`，默认 `1.0` 秒。
- Produces: `YawEquivalenceConfig`，只含方块语义等价角配置。
- Removes: `J6ControlConfig`、`YawContinuityConfig::enabled/pick_yaw_mode/interpolation_min_total_distance_mm`。

- [ ] **Step 1: 写配置失败测试**

在 `test_transfer_runtime_config.cpp` 中用字面量断言新默认值和边界：

```cpp
TEST(TransferRuntimeConfigTest, UsesBoundedFastTransferDefaults) {
  const letbe::AppConfig config;
  EXPECT_FALSE(config.transfer_motion.enabled);
  EXPECT_EQ(config.transfer_motion.preparation_ik_attempts, 3);
  EXPECT_DOUBLE_EQ(config.transfer_motion.joint_speed_deg_s, 80.0);
  EXPECT_DOUBLE_EQ(config.transfer_motion.max_other_joint_jump_deg, 120.0);
  EXPECT_DOUBLE_EQ(config.transfer_motion.max_j6_jump_deg, 180.0);
  EXPECT_DOUBLE_EQ(config.move_service.feedback_timeout_sec, 1.0);
}

TEST(TransferRuntimeConfigTest, RejectsSpeedAboveXarmLimit) {
  letbe::AppConfig config;
  config.transfer_motion.joint_speed_deg_s = 120.1;
  ExpectInvalid(config, "transfer_motion/joint_speed_deg_s");
}
```

再补 `preparation_ik_attempts=0/6`、`max_j6_jump_deg>180` 和非有限数失败用例；生产代码若错误保留无限速度、无限重试或旧 J6 依赖，这些测试必须失败。

- [ ] **Step 2: 运行配置测试并确认按预期失败**

Run: `catkin_make run_tests_letbe_gtest_test_transfer_runtime_config`

Expected: FAIL，缺少新字段或默认速度仍为 `60.0`。

- [ ] **Step 3: 最小化实现新配置结构和验证**

将结构收敛为：

```cpp
struct TransferMotionConfig {
  bool enabled = false;
  int preparation_ik_attempts = 3;
  double joint_speed_deg_s = 80.0;
  double joint_acc_deg_s2 = 180.0;
  double joint_tolerance_deg = 2.0;
  double timeout_sec = 12.0;
  double max_other_joint_jump_deg = 120.0;
  double max_j6_jump_deg = 180.0;
};
```

把 `feedback_timeout_sec` 移入 `MoveServiceConfig`。删除运行配置中的机械连续角字段；把语义等价角结构重命名为 `YawEquivalenceConfig` 和 `AppConfig::yaw_equivalence`。

- [ ] **Step 4: 写并运行固定抓取 yaw 行为测试**

构造前一块以任意 yaw 结束的两步命令，断言每一步 `pick_yaw_rad` 都等于配置的固定抓取角，而 BLUE/GREEN 等合法形状仍能生成 `180°` 等价候选。先运行观察旧连续逻辑失败，再删除 `ComputePickYaw`、`InitialYawForContinuity` 和 `yaw_continuity_selected`。同步把速度离线报告收敛为“等价角开/关”比较，不再生成连续抓取 yaw 场景。

Run: `catkin_make run_tests_letbe_gtest_test_vision_execution_gate run_tests_letbe_gtest_test_yaw_candidates`

Expected: PASS after implementation。

- [ ] **Step 5: 提交配置与语义清理**

```bash
git add src/letbe/include/letbe/runtime_config.h src/letbe/src/runtime_config.cpp src/letbe/include/letbe/types.h src/letbe/src/yaw_candidates.cpp src/letbe/src/vision_pipeline.cpp src/letbe/src/speed_report_compare_node.cpp src/letbe/speed_report/README.md src/letbe/test/test_j6_runtime_config.cpp src/letbe/test/test_transfer_runtime_config.cpp src/letbe/test/test_yaw_candidates.cpp src/letbe/test/test_vision_execution_gate.cpp src/letbe/CMakeLists.txt
git commit -m "refactor: remove continuous yaw runtime configuration"
```

---

### Task 2: 实现有限端点候选准备与实时选择

**Files:**
- Create: `src/letbe/include/letbe/joint_transfer_candidates.h`
- Create: `src/letbe/src/joint_transfer_candidates.cpp`
- Create: `src/letbe/test/test_joint_transfer_candidates.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: `Pose6`、`Joint6`、Task 1 的 `TransferMotionConfig`。
- Produces: `PreparedJointCandidates PrepareJointCandidates(const Pose6&, int, const IkCandidateSolver&, const FkCandidateSolver&)`。
- Produces: `LiveJointSelection SelectLiveJointCandidate(const Joint6&, const std::vector<Joint6>&, const TransferMotionConfig&)`。

- [ ] **Step 1: 写候选准备失败测试**

测试以完整 `IkResult`/`FkResult` 数据模拟外部 xArm 边界，但断言真实纯函数输出：

```cpp
TEST(JointTransferCandidatesTest, StopsAtConfiguredAttemptsAndKeepsValidUniqueCandidates) {
  int calls = 0;
  const auto result = letbe::PrepareJointCandidates(
      TargetPose(), 3,
      [&](const letbe::Pose6&) {
        ++calls;
        return calls == 1 ? FailedIk() : ValidIk(10.0 * calls);
      },
      [](const letbe::Joint6&) { return MatchingFk(); });
  EXPECT_EQ(calls, 3);
  EXPECT_EQ(result.candidates.size(), 2u);
}

TEST(JointTransferCandidatesTest, ReturnsFallbackReadyWhenEveryIkFails) {
  const auto result = letbe::PrepareJointCandidates(
      TargetPose(), 3, AlwaysFailedIk(), MatchingFkSolver());
  EXPECT_TRUE(result.candidates.empty());
  EXPECT_FALSE(result.reason.empty());
}
```

生产代码若无限重试、把端点失败升级成整轮失败或保留重复候选，测试必须失败。

- [ ] **Step 2: 运行新测试并确认编译失败**

Run: `catkin_make run_tests_letbe_gtest_test_joint_transfer_candidates`

Expected: FAIL，头文件和函数尚不存在。

- [ ] **Step 3: 最小实现有限 IK/FK 准备**

公开类型固定为：

```cpp
struct PreparedJointCandidates {
  std::vector<Joint6> candidates;
  std::string reason;
};

struct LiveJointSelection {
  bool use_joint_transfer = false;
  Joint6 target{};
  std::vector<Joint6> ranked_candidates;
  std::string reason;
};
```

FK 容差沿用 `0.5 mm / 0.5°`；候选六关节差小于 `1e-5 rad` 视为重复。

- [ ] **Step 4: 写 J6 最近等价表示和跳变失败测试**

覆盖字面量场景：实时 J6=`350°`、IK J6=`-10°` 时选择 `350°`；实时 J6=`-350°`、IK J6=`10°` 时选择 `-350°`；所有 `2π` 表示超出 `[-360°,360°]` 或 J1–J5/J6 跳变超阈值时返回回退。候选按手算总角行程排序。

- [ ] **Step 5: 实现实时候选规范化、过滤和排序**

只枚举 `raw_j6 + k*2π` 且 `k∈{-1,0,1}`，保留 `[-2π,2π]` 内表示；不保存跨步骤连续状态，不生成解缠动作。

- [ ] **Step 6: 运行候选模块测试**

Run: `catkin_make run_tests_letbe_gtest_test_joint_transfer_candidates`

Expected: PASS。

- [ ] **Step 7: 提交候选模块**

```bash
git add src/letbe/include/letbe/joint_transfer_candidates.h src/letbe/src/joint_transfer_candidates.cpp src/letbe/test/test_joint_transfer_candidates.cpp src/letbe/CMakeLists.txt
git commit -m "feat: prepare bounded joint transfer candidates"
```

---

### Task 3: 让持物高位段在运动前实时选择或回退

**Files:**
- Modify: `src/letbe/srv/Move_once.srv`
- Modify: `src/letbe/include/letbe/motion_sequence.h`
- Modify: `src/letbe/src/motion_sequence.cpp`
- Modify: `src/letbe/src/move_service_node.cpp`
- Modify: `src/letbe/test/test_motion_sequence.cpp`
- Modify: `src/letbe/test/test_xarm_planning_client.cpp`

**Interfaces:**
- Consumes: 扁平化的 `float32[] transfer_joint_candidates`，长度必须是 6 的倍数。
- Produces: `MoveTransferFn(const std::vector<Joint6>& candidates, const Pose6& cartesian_target)`。
- Produces: 响应 `transfer_mode` 为实际的 `joint_ik` 或 `cartesian_fallback`。

- [ ] **Step 1: 写运动序列回退测试**

给 `PreparedPickPlaceStep` 提供候选，但让 `move_transfer` 返回成功的 `cartesian_fallback`；断言吸盘开启、取料抬升完成后只调用一次 transfer 边界并继续放置。另写关节命令已失败的用例，断言不会执行放置接触或关闭吸盘。

Run: `catkin_make run_tests_letbe_gtest_test_motion_sequence`

Expected: FAIL，旧接口只有单个 `move_joint`，无法表达实时回退。

- [ ] **Step 2: 修改 motion sequence 单一转运接口**

使用：

```cpp
struct TransferMotionResult {
  MotionResult motion;
  std::string mode = "cartesian_fallback";
};

using MoveTransferFn = std::function<TransferMotionResult(
    const std::vector<Joint6>& candidates,
    const Pose6& cartesian_target)>;
```

`ExecutePreparedStep` 在 `pick_lift` 成功后只调用该接口。它不自行重试运动；回退必须发生在任何关节运动提交之前。

- [ ] **Step 3: 写 move service 边界测试**

通过 `XarmPlanningClient` 的真实请求转换测试以下行为：实时候选存在且 `/check_joint_path` 通过才产生弧度速度的关节请求；检查返回拒绝或传输失败时不调用 `MoveJoints`，而转用笛卡尔目标；`MoveJoints` 已失败时不再回退。

- [ ] **Step 4: 实现实时选择、控制器检查和回退**

为 `move_service_node` 增加 `/xarm/check_joint_path` client。高位段执行顺序固定为：

```cpp
const LiveJointSelection selection = SelectLiveJointCandidate(
    ReadState().joints, candidates, config_.transfer_motion);
for (const Joint6& target : selection.ranked_candidates) {
  if (!planning_client_->CheckJointPath(
          {target}, speed_rad_s, acceleration_rad_s2).ok) {
    continue;
  }
  return MoveJointsOnce(target);  // 发出后失败不回退
}
return MovePose(place_approach, false);  // 尚未发关节命令
```

更新响应计时和 `ExecutionStatus`，保证报告实际模式而不是请求意图。

- [ ] **Step 5: 运行运动与 xArm client 测试**

Run: `catkin_make run_tests_letbe_gtest_test_motion_sequence run_tests_letbe_gtest_test_xarm_planning_client run_tests_letbe_gtest_test_joint_transfer_candidates`

Expected: PASS。

- [ ] **Step 6: 提交实时回退执行器**

```bash
git add src/letbe/srv/Move_once.srv src/letbe/include/letbe/motion_sequence.h src/letbe/src/motion_sequence.cpp src/letbe/src/move_service_node.cpp src/letbe/test/test_motion_sequence.cpp src/letbe/test/test_xarm_planning_client.cpp
git commit -m "feat: fall back before unsafe joint transfer"
```

---

### Task 4: 用确定性准备替换全局 J6 预检

**Files:**
- Modify: `src/letbe/src/planner_node.cpp`
- Modify: `src/letbe/include/letbe/execution_approval_gate.h`
- Modify: `src/letbe/src/execution_approval_gate.cpp`
- Modify: `src/letbe/test/test_execution_approval_gate.cpp`
- Create: `src/letbe/include/letbe/execution_route.h`
- Create: `src/letbe/src/execution_route.cpp`
- Create: `src/letbe/test/test_execution_route.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Produces: `ExecutionRoute SelectExecutionRoute(bool dry_run, const TransferMotionConfig&)`。
- Produces: `TransferPreparationSummary PrepareTransferCommands(std::vector<RobotCommand>*)`，统计 `joint_ik_steps`、`fallback_steps` 和 IK/FK 调用数。
- Changes: `ManualExecutionApprovalRequired(bool dry_run, const TransferMotionConfig&)`。

- [ ] **Step 1: 写执行路由失败测试**

```cpp
TEST(ExecutionRouteTest, DisabledTransferUsesImmediateLegacyExecution) {
  letbe::TransferMotionConfig transfer;
  transfer.enabled = false;
  EXPECT_EQ(letbe::SelectExecutionRoute(false, transfer),
            letbe::ExecutionRoute::kLegacyImmediate);
}

TEST(ExecutionRouteTest, EnabledTransferPreparesThenWaitsForApproval) {
  letbe::TransferMotionConfig transfer;
  transfer.enabled = true;
  EXPECT_EQ(letbe::SelectExecutionRoute(false, transfer),
            letbe::ExecutionRoute::kPrepareAndAuthorize);
}
```

生产代码若仍让关闭状态进入 `PreflightRun()`，这个边界测试必须失败。

- [ ] **Step 2: 运行路由测试并确认失败**

Run: `catkin_make run_tests_letbe_gtest_test_execution_route`

Expected: FAIL，新接口不存在。

- [ ] **Step 3: 实现纯路由并修改授权条件**

`dry_run` 返回 `kDryRun`；只有 `transfer.enabled=true` 的正式运行需要人工授权。更新现有授权门测试，保留提前授权拒绝、一次消费和下一轮不可复用。

- [ ] **Step 4: 写端点准备集成测试**

把准备循环抽成可注入 IK/FK 的小函数，以两步命令测试：第一步得到候选、第二步全部失败；断言整轮准备成功、统计为 `joint_ik=1/fallback=1`，每步只传 waypoint 3，调用数不超过 `2 × attempts`。

- [ ] **Step 5: 替换 planner 正式执行路径**

删除 `PreflightRun`、`ValidateFinalist`、`BuildFinalistTransition`、`ExecuteFrozenStep`、解缠和整轮控制器混合检查。`ImageCallback` 使用：

```cpp
if (!config_.transfer_motion.enabled) {
  ExecuteCommands(result.commands);
  return;
}
const TransferPreparationSummary summary =
    PrepareTransferCommands(&result.commands);
PublishTransferReady(summary);
WaitForSingleExecutionAuthorization();
RevalidateRobotReady();
ExecuteCommands(result.commands);
```

`PrepareTransferCommands` 永不因候选为空返回整轮失败；服务整体不可用时把剩余步骤全部标记回退。开始按钮前发布 `preparing_transfer`、`transfer_ready` 和 `awaiting_execution`。

- [ ] **Step 6: 运行路由、授权与准备测试**

Run: `catkin_make run_tests_letbe_gtest_test_execution_route run_tests_letbe_gtest_test_execution_approval_gate`

Expected: PASS。

- [ ] **Step 7: 提交简化规划器**

```bash
git add src/letbe/src/planner_node.cpp src/letbe/include/letbe/execution_approval_gate.h src/letbe/src/execution_approval_gate.cpp src/letbe/test/test_execution_approval_gate.cpp src/letbe/include/letbe/execution_route.h src/letbe/src/execution_route.cpp src/letbe/test/test_execution_route.cpp src/letbe/CMakeLists.txt
git commit -m "refactor: replace global J6 preflight with endpoint preparation"
```

---

### Task 5: 删除自定义 J6 监控与废弃全局规划组件

**Files:**
- Modify: `src/letbe/include/letbe/arrival_monitor.h`
- Modify: `src/letbe/src/arrival_monitor.cpp`
- Modify: `src/letbe/include/letbe/motion_result.h`
- Modify: `src/letbe/include/letbe/xarm_planning_client.h`
- Modify: `src/letbe/src/xarm_planning_client.cpp`
- Modify: `src/letbe/test/test_arrival_monitor.cpp`
- Modify: `src/letbe/CMakeLists.txt`
- Delete: `src/letbe/include/letbe/adaptive_j6_path.h`
- Delete: `src/letbe/include/letbe/controller_motion_plan.h`
- Delete: `src/letbe/include/letbe/j6_run_search.h`
- Delete: `src/letbe/include/letbe/j6_safety_planner.h`
- Delete: `src/letbe/include/letbe/preflight_metrics.h`
- Delete: `src/letbe/include/letbe/wrist_branch_continuity.h`
- Delete: `src/letbe/src/adaptive_j6_path.cpp`
- Delete: `src/letbe/src/controller_motion_plan.cpp`
- Delete: `src/letbe/src/j6_run_search.cpp`
- Delete: `src/letbe/src/j6_safety_planner.cpp`
- Delete: `src/letbe/src/preflight_metrics.cpp`
- Delete: `src/letbe/src/wrist_branch_continuity.cpp`
- Delete: `src/letbe/test/test_adaptive_j6_path.cpp`
- Delete: `src/letbe/test/test_controller_motion_plan.cpp`
- Delete: `src/letbe/test/test_j6_run_search.cpp`
- Delete: `src/letbe/test/test_j6_safety_planner.cpp`
- Delete: `src/letbe/test/test_preflight_metrics.cpp`
- Delete: `src/letbe/test/test_wrist_branch_continuity.cpp`

**Interfaces:**
- Removes: `ArrivalLimits::j6_center_rad` 和 `hard_j6_limit_rad`。
- Keeps: feedback missing/stale、controller error、deadline、有限值和到位稳定样本检查。
- Simplifies: `XarmPlanningOptions` 只含 feedback timeout、joint tolerance、poll interval 和 stable samples。

- [ ] **Step 1: 写到位监控失败测试**

构造 J6=`190°` 但反馈新鲜、控制器无错且 TCP 已到目标的状态，断言监控按到位处理，而不是返回 `kHardJ6Limit`。另保留反馈陈旧、控制器错误、超时和非有限值测试，证明删除的是应用层角度阻断而非通用安全检查。

- [ ] **Step 2: 运行到位测试并确认旧逻辑失败**

Run: `catkin_make run_tests_letbe_gtest_test_arrival_monitor`

Expected: FAIL，旧代码返回 `kHardJ6Limit`。

- [ ] **Step 3: 删除 J6 到位阻断并精简 planning client**

移除 `MotionErrorCode::kHardJ6Limit`，并移除不再使用的 Cartesian 采样、整轮 mixed path check 和相关 service callback；保留 `SolvePose`、`SolveJoints`、`CheckJointPath`、`MoveJoints`。

- [ ] **Step 4: 删除废弃源文件与 CMake 目标**

删除上述连续规划文件、单元测试和链接项。运行 `rg` 确认正式源代码不再引用 `PreflightRun`、`j6_control`、`auto_unwind`、`J6Run` 或 `AdaptiveJ6`。

- [ ] **Step 5: 运行核心运动测试**

Run: `catkin_make run_tests_letbe_gtest_test_arrival_monitor run_tests_letbe_gtest_test_xarm_planning_client run_tests_letbe_gtest_test_motion_sequence`

Expected: PASS。

- [ ] **Step 6: 提交删除**

```bash
git add -A src/letbe/include/letbe src/letbe/src src/letbe/test src/letbe/CMakeLists.txt
git commit -m "refactor: remove global J6 continuity planner"
```

---

### Task 6: 迁移前端、现场配置和公开状态

**Files:**
- Modify: `src/letbe/config/app.yaml`
- Modify: `src/letbe/src/runtime_config_writer.cpp`
- Modify: `src/letbe/src/calibration_ui_node.cpp`
- Modify: `src/letbe/web/calibration_ui/run.html`
- Modify: `src/letbe/web/calibration_ui/run.js`
- Modify: `src/letbe/web/calibration_ui/styles.css`
- Modify: `src/letbe/test/test_runtime_config_writer.cpp`
- Delete: `src/letbe/test/test_calibration_ui_j6_controls.cpp`
- Create: `src/letbe/test/test_calibration_ui_transfer_controls.cpp`
- Modify: `src/letbe/test/test_run_ui_logic.js`
- Modify: `src/letbe/test/test_runtime_status_json.cpp`
- Modify: `src/letbe/msg/ExecutionStatus.msg`

**Interfaces:**
- Frontend fields: exactly the eight `transfer_motion/*` keys from Task 1。
- Status: `preparing_transfer`、`transfer_ready`、`awaiting_execution`、`execution_authorized`、`executing`。
- Removes: 连续角、解缠、J6 软件安全开关和 `mode=joint_ik/cartesian` 选择器。

- [ ] **Step 1: 写配置写入和前端行为失败测试**

测试总开关、IK 次数和七个数值字段可往返写入；`80.0` 和 `120.0` 合法，`120.1` 被拒绝。Node 测试断言：开关关闭显示“Enter 后直接执行”，开启且准备中禁用按钮，`awaiting_execution` 启用“开始执行”，准备结果显示 `快速 N / 回退 M`。

Run: `catkin_make run_tests_letbe_gtest_test_runtime_config_writer run_tests_letbe_gtest_test_calibration_ui_j6_controls && node src/letbe/test/test_run_ui_logic.js`

Expected: FAIL，页面仍依赖 `j6_control` 和 `transfer_motion/mode`。

- [ ] **Step 2: 迁移 app.yaml**

删除 `yaw_continuity` 的连续抓取字段和完整 `j6_control` 块，将等价角字段迁移到 `yaw_equivalence`。把高位转运块改为设计中的八个字段；公开默认继续使用 `enabled: false`，速度默认设为 `80.0`，操作者通过总开关开启真机测试。

- [ ] **Step 3: 修改后端字段描述和启动快照**

运行状态只根据启动时验证过的 `transfer_motion.enabled` 判断是否需要开始按钮，页面运行期间修改表单不能改变当前轮授权逻辑。

- [ ] **Step 4: 修改页面与状态文案**

面板标题改为“高位关节转运状态”，保留总开关、参数和开始按钮。删除解缠、软硬限位、连续角提示；保留实际 J6 反馈值作为只读遥测，不用它阻断执行。

- [ ] **Step 5: 更新消息并运行前端/后端测试**

从 `ExecutionStatus.msg` 删除 `planned_unwind` 和 `unwind_reason`，保留 `j6_rad`、实际 `transfer_mode` 和错误字段。

Run: `catkin_make run_tests_letbe_gtest_test_runtime_config_writer run_tests_letbe_gtest_test_calibration_ui_j6_controls run_tests_letbe_gtest_test_runtime_status_json && node --check src/letbe/web/calibration_ui/run.js && node src/letbe/test/test_run_ui_logic.js`

Expected: PASS。

- [ ] **Step 6: 提交配置和页面**

```bash
git add src/letbe/config/app.yaml src/letbe/src/runtime_config_writer.cpp src/letbe/src/calibration_ui_node.cpp src/letbe/web/calibration_ui/run.html src/letbe/web/calibration_ui/run.js src/letbe/web/calibration_ui/styles.css src/letbe/test/test_runtime_config_writer.cpp src/letbe/test/test_calibration_ui_transfer_controls.cpp src/letbe/test/test_calibration_ui_j6_controls.cpp src/letbe/test/test_run_ui_logic.js src/letbe/test/test_runtime_status_json.cpp src/letbe/msg/ExecutionStatus.msg src/letbe/CMakeLists.txt
git commit -m "feat: expose simple high joint transfer controls"
```

---

### Task 7: 重写当前工程文档并做完整验证

**Files:**
- Modify: `README.md`
- Modify: `docs/02-architecture.md`
- Modify: `docs/03-configuration.md`
- Modify: `docs/06-strategy.md`
- Delete: `docs/07-motion-and-j6.md`
- Create: `docs/07-motion-and-transfer.md`
- Modify: `docs/08-operation.md`
- Modify: `docs/09-safety.md`
- Modify: `docs/10-troubleshooting.md`
- Modify: `docs/11-testing.md`
- Modify: `docs/development-tools.md`
- Modify: `src/letbe/test/test_public_repository_contract.cpp`

**Interfaces:**
- Documents: 关闭总开关的原始流程、开启后的准备/授权/实时回退、参数范围、调速顺序和日志判断。
- Removes: “整轮 J6 预检必须成功”“自动解缠”“软件 ±180° 硬限位”等已删除行为。

- [ ] **Step 1: 更新仓库契约测试**

契约测试运行配置加载器并断言发布默认配置 `enabled: false`、速度 `80`、反馈超时位于 `move_service`；不使用源码字符串检索证明删除行为。

- [ ] **Step 2: 重写四份用户文档**

文档只描述当前架构，不写“过去优化了什么”。明确：高位转运失败自动回退；只有关节命令已经发出后的错误才持物停机；开关关闭不会出现准备状态；形状等价角仍存在但不继承上一块抓取 yaw。

- [ ] **Step 3: 运行静态完整性检查**

Run: `rg -n "j6_control|auto_unwind|continuity_enabled|PreflightRun|global J6 preflight" src/letbe docs README.md -g '!superpowers/**'`

Expected: 无正式配置、运行代码或当前用户文档命中；只允许已提交历史设计文档命中。

Run: `xmllint --noout src/letbe/launch/full_system.launch`

Expected: PASS。

- [ ] **Step 4: 运行 letbe 全量测试**

Run: `catkin_make run_tests_letbe`

Run: `catkin_test_results --all build/test_results/letbe`

Expected: 0 errors, 0 failures。

- [ ] **Step 5: 构建完整工作空间**

Run: `catkin_make -DCATKIN_WHITELIST_PACKAGES=""`

Expected: 29 个工作空间包配置和编译完成，`planner_node`、`move_service_node`、`calibration_ui_node` 链接成功。

- [ ] **Step 6: 最终差异与配置核对**

Run: `git diff --check`

Run: `git status --short`

确认没有生成物、日志或用户无关文件进入提交；确认 `app.yaml` 只包含本设计授权的配置迁移。

- [ ] **Step 7: 提交文档与契约**

```bash
git add README.md docs/02-architecture.md docs/03-configuration.md docs/06-strategy.md docs/07-motion-and-j6.md docs/07-motion-and-transfer.md docs/08-operation.md docs/09-safety.md docs/10-troubleshooting.md docs/11-testing.md docs/development-tools.md src/letbe/test/test_public_repository_contract.cpp
git commit -m "docs: explain deterministic high joint transfer"
```

---

## 真机交接检查

软件实现不能声明真机可行性已经验证。交接给操作者时按下列顺序测试，每一级通过再升级：

1. 总开关关闭，空载跑一轮，日志不得出现 `preparing_transfer`，Enter 后应直接执行；
2. 总开关开启、`80°/s`、空载，准备后按钮可点，观察快速/回退统计；
3. 少块带载覆盖近距离、远距离和大 yaw，确认 `joint_ik` 与 `cartesian_fallback` 都能完成；
4. 完整 34 步带载，记录每步 `transfer_mode` 和 `transfer_motion_sec`；
5. 稳定后把速度改为 `100°/s` 重复第 2–4 级；不超过 `120°/s`。

任一级若出现控制器错误、异常振动、线缆受力或关节命令发出后失败，停止升级并保留对应日志。
