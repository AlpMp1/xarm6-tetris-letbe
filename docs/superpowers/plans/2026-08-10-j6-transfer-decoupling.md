# J6 Transfer Decoupling Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 关闭连续角时取消 ±150°软规划门槛但保留 ±180°硬保护，使高位 `joint_ik` 独立执行，并阻止失败任务在后续图像帧重复计算。

**Architecture:** 在 `j6_safety_planner` 中提供唯一的“有效规划边界”函数，安全规划器和 `planner_node` 的自适应 IK 使用同一结果。连续角关闭时该边界等于硬边界，开启时仍取规划边界与预测余量边界中更严格者。预检失败通过状态锁存停止后续帧处理；控制器校验开始前发布独立、可观察的状态。

**Tech Stack:** ROS1 Noetic、C++17、catkin、GoogleTest、xArm ROS 服务。

## Global Constraints

- 连续角关闭时保持现有抓取 yaw 和方块等价角语义。
- 连续角关闭时不继承跨步骤腕部角度、不自动解缠、不使用 `planning_limit_deg` 或 `prediction_margin_deg` 拒绝路径。
- `hard_limit_deg`、实时反馈、IK 可达性、J1–J5 分支连续性和最大关节跳变保护始终有效。
- `transfer_motion.enabled=true` 与 `mode=joint_ik` 不得依赖 `continuity_enabled`。
- 单步高位关节不可行且 `fallback_before_pick=true` 时只回退该步。
- 不修改、暂存或提交 `src/letbe/config/app.yaml`。

---

## File Map

- `src/letbe/include/letbe/j6_safety_planner.h`：公开有效 J6 规划边界接口。
- `src/letbe/src/j6_safety_planner.cpp`：统一软/硬边界选择和候选安全判断。
- `src/letbe/src/planner_node.cpp`：自适应 IK 使用统一边界；预检失败锁存；发布控制器预检状态。
- `src/letbe/include/letbe/preflight_attempt_latch.h`：记录未尝试、已尝试、失败锁存状态。
- `src/letbe/include/letbe/preflight_metrics.h`、`src/letbe/src/preflight_metrics.cpp`：生成稳定的控制器预检状态文本。
- `src/letbe/test/test_j6_safety_planner.cpp`：软限位解耦、硬限位、高位关节回归测试。
- `src/letbe/test/test_preflight_attempt_latch.cpp`：失败后拒绝继续处理帧的状态测试。
- `src/letbe/test/test_preflight_metrics.cpp`：控制器预检状态文本测试。
- `docs/07-motion-and-j6.md`、`docs/10-troubleshooting.md`：更新操作语义和失败判定说明。

---

### Task 1: 统一连续角开关对应的有效 J6 规划边界

**Files:**
- Modify: `src/letbe/include/letbe/j6_safety_planner.h`
- Modify: `src/letbe/src/j6_safety_planner.cpp`
- Modify: `src/letbe/src/planner_node.cpp:744-766`
- Test: `src/letbe/test/test_j6_safety_planner.cpp`

**Interfaces:**
- Produces: `double EffectiveJ6PlanningLimitRad(const J6ControlConfig& config)`。
- Consumes: `J6ControlConfig::{safety_enabled,continuity_enabled,planning_limit_deg,hard_limit_deg,prediction_margin_deg}`。

- [ ] **Step 1: 写入失败测试**

在 `test_j6_safety_planner.cpp` 增加：

```cpp
TEST(J6SafetyPlannerTest, DisabledContinuityUsesOnlyTheHardBoundary) {
  J6ControlConfig disabled = SafetyConfig();
  disabled.continuity_enabled = false;
  disabled.auto_unwind_enabled = true;

  EXPECT_NEAR(letbe::EffectiveJ6PlanningLimitRad(disabled), Deg(180.0), 1e-9);
  EXPECT_EQ(Select(Joint6{}, {Candidate(0, {160.0})}, true, 0.0, false,
                   disabled).code,
            J6DecisionCode::kUseCandidate);
  EXPECT_EQ(Select(Joint6{}, {Candidate(0, {180.0})}, true, 0.0, false,
                   disabled).code,
            J6DecisionCode::kHardLimit);
}

TEST(J6SafetyPlannerTest, EnabledContinuityKeepsTheConfiguredSoftBoundary) {
  const J6ControlConfig enabled = SafetyConfig();
  EXPECT_NEAR(letbe::EffectiveJ6PlanningLimitRad(enabled), Deg(150.0), 1e-9);
  EXPECT_EQ(Select(Joint6{}, {Candidate(0, {150.0})}, true, 0.0, false,
                   enabled).code,
            J6DecisionCode::kNoSafeCandidate);
}
```

- [ ] **Step 2: 运行测试并确认 RED**

Run:

```bash
catkin_make --pkg letbe tests
devel/lib/letbe/test_j6_safety_planner --gtest_filter='*DisabledContinuityUsesOnlyTheHardBoundary:*EnabledContinuityKeepsTheConfiguredSoftBoundary'
```

Expected: 编译失败，提示 `EffectiveJ6PlanningLimitRad` 未定义；这是预期 RED。

- [ ] **Step 3: 实现最小边界函数并统一调用点**

在头文件声明：

```cpp
double EffectiveJ6PlanningLimitRad(const J6ControlConfig& config);
```

在 `j6_safety_planner.cpp` 实现：

```cpp
double EffectiveJ6PlanningLimitRad(const J6ControlConfig& config) {
  const double hard = DegToRad(config.hard_limit_deg);
  if (!config.safety_enabled || !config.continuity_enabled) {
    return hard;
  }
  return std::min(DegToRad(config.planning_limit_deg),
                  hard - DegToRad(config.prediction_margin_deg));
}
```

`EvaluateCandidate` 先独立检查硬边界，再以该函数结果检查规划边界；删除重复的预测余量分支。`PlannerNode::AdaptiveOptions()` 也调用该函数，确保自适应 IK 不再保留旧的 ±150°门槛。

- [ ] **Step 4: 运行聚焦测试并确认 GREEN**

Run:

```bash
catkin_make --pkg letbe tests
devel/lib/letbe/test_j6_safety_planner
devel/lib/letbe/test_adaptive_j6_path
```

Expected: 两个测试程序全部通过。

- [ ] **Step 5: 提交**

```bash
git add src/letbe/include/letbe/j6_safety_planner.h \
        src/letbe/src/j6_safety_planner.cpp \
        src/letbe/src/planner_node.cpp \
        src/letbe/test/test_j6_safety_planner.cpp
git commit -m "fix: decouple J6 soft limits from joint transfer"
```

---

### Task 2: 回归验证连续角关闭时高位关节传送仍保留

**Files:**
- Modify: `src/letbe/test/test_j6_safety_planner.cpp`
- Modify: `src/letbe/test/test_controller_motion_plan.cpp`
- Production behavior already supplied by: `src/letbe/src/j6_safety_planner.cpp` and `src/letbe/src/controller_motion_plan.cpp`

**Interfaces:**
- Consumes: `PlanJointTransfer(...)`、`BuildControllerMotionPlan(...)`。
- Verifies: 连续角关闭不改变 `RobotCommand::use_joint_transfer`，关节速度仍只做一次 degree-to-radian 转换。

- [ ] **Step 1: 写入高位关节失败回归测试**

在 `test_j6_safety_planner.cpp` 增加：

```cpp
TEST(J6SafetyPlannerTest, DisabledContinuityStillPlansHighJointTransfer) {
  J6ControlConfig disabled = SafetyConfig();
  disabled.continuity_enabled = false;
  Joint6 current{};
  Joint6 lift{};
  Joint6 place{};
  place[0] = Deg(20.0);
  place[5] = Deg(160.0);

  const letbe::JointTransferPlan plan = letbe::PlanJointTransfer(
      disabled, TransferConfig(), current, lift, place);

  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_NEAR(plan.transfer_joints[5], Deg(160.0), 1e-9);
}
```

在 `test_controller_motion_plan.cpp` 构造 `continuity_enabled=false`、`use_joint_transfer=true` 的单步计划，并断言关节段存在且：

```cpp
EXPECT_EQ(plan.segments[3].motion.primitive,
          letbe::ControllerMotionPrimitive::kJoint);
EXPECT_NEAR(plan.segments[3].motion.speed, 60.0 * kPi / 180.0, 1e-9);
```

- [ ] **Step 2: 运行测试并确认现状**

Run:

```bash
catkin_make --pkg letbe tests
devel/lib/letbe/test_j6_safety_planner --gtest_filter='*DisabledContinuityStillPlansHighJointTransfer'
devel/lib/letbe/test_controller_motion_plan --gtest_filter='*DisabledContinuity*'
```

Expected: 安全规划测试在 Task 1 前会因 150°软限位失败；Task 1 后通过。控制器计划测试应通过，证明速度链路未被连续角开关改变；若失败，只修复连续角条件耦合，不改等价角规则。

- [ ] **Step 3: 运行相关完整测试**

```bash
devel/lib/letbe/test_j6_safety_planner
devel/lib/letbe/test_controller_motion_plan
devel/lib/letbe/test_yaw_run_search
devel/lib/letbe/test_j6_run_search
```

Expected: 全部通过，关闭连续角仍优先基线语义候选。

- [ ] **Step 4: 提交**

```bash
git add src/letbe/test/test_j6_safety_planner.cpp \
        src/letbe/test/test_controller_motion_plan.cpp
git commit -m "test: cover independent high joint transfer"
```

---

### Task 3: 锁存预检失败并停止后续图像帧重算

**Files:**
- Modify: `src/letbe/include/letbe/preflight_attempt_latch.h`
- Modify: `src/letbe/src/planner_node.cpp:1250-1265,1374-1382`
- Test: `src/letbe/test/test_preflight_attempt_latch.cpp`

**Interfaces:**
- Produces: `void MarkFailed()`、`bool failed() const`、`bool ShouldProcessFrame() const`。
- Consumes: `PlannerNode::ImageCallback` 在图像解码前检查 `ShouldProcessFrame()`。

- [ ] **Step 1: 写入失败测试**

```cpp
TEST(PreflightAttemptLatchTest, FailedAttemptBlocksFramesUntilReset) {
  letbe::PreflightAttemptLatch latch;

  EXPECT_TRUE(latch.ShouldProcessFrame());
  ASSERT_TRUE(latch.TryBegin());
  latch.MarkFailed();

  EXPECT_TRUE(latch.failed());
  EXPECT_FALSE(latch.ShouldProcessFrame());
  EXPECT_FALSE(latch.TryBegin());

  latch.Reset();
  EXPECT_FALSE(latch.failed());
  EXPECT_TRUE(latch.ShouldProcessFrame());
  EXPECT_TRUE(latch.TryBegin());
}
```

- [ ] **Step 2: 运行测试并确认 RED**

```bash
catkin_make --pkg letbe tests
devel/lib/letbe/test_preflight_attempt_latch --gtest_filter='*FailedAttemptBlocksFramesUntilReset'
```

Expected: 编译失败，缺少三个新方法。

- [ ] **Step 3: 实现最小失败状态并接入回调**

锁存器增加 `failed_`：

```cpp
void MarkFailed() { failed_ = true; }
bool failed() const { return failed_; }
bool ShouldProcessFrame() const { return !failed_; }
void Reset() {
  attempted_ = false;
  failed_ = false;
}
```

`ImageCallback` 在图像转换前增加：

```cpp
if (!preflight_attempt_latch_.ShouldProcessFrame()) {
  return;
}
```

`PreflightRun` 返回失败后，在发布错误前调用：

```cpp
preflight_attempt_latch_.MarkFailed();
```

- [ ] **Step 4: 运行聚焦测试并确认 GREEN**

```bash
catkin_make --pkg letbe tests
devel/lib/letbe/test_preflight_attempt_latch
```

Expected: 全部通过。

- [ ] **Step 5: 提交**

```bash
git add src/letbe/include/letbe/preflight_attempt_latch.h \
        src/letbe/src/planner_node.cpp \
        src/letbe/test/test_preflight_attempt_latch.cpp
git commit -m "fix: latch failed full-run preflight"
```

---

### Task 4: 明确显示控制器预检阶段

**Files:**
- Modify: `src/letbe/include/letbe/preflight_metrics.h`
- Modify: `src/letbe/src/preflight_metrics.cpp`
- Modify: `src/letbe/src/planner_node.cpp:970-980`
- Test: `src/letbe/test/test_preflight_metrics.cpp`

**Interfaces:**
- Produces: `std::string FormatControllerPreflightStatus(std::size_t segment_count)`。
- Consumes: `ControllerMotionPlan::segments.size()`。

- [ ] **Step 1: 写入失败测试**

```cpp
TEST(PreflightMetricsTest, FormatsControllerStageWithExactSegmentCount) {
  EXPECT_EQ(letbe::FormatControllerPreflightStatus(204),
            "本地预检完成，控制器整轮校验中（204 段）");
}
```

- [ ] **Step 2: 运行并确认 RED**

```bash
catkin_make --pkg letbe tests
devel/lib/letbe/test_preflight_metrics --gtest_filter='*FormatsControllerStageWithExactSegmentCount'
```

Expected: 编译失败，函数不存在。

- [ ] **Step 3: 实现格式化并发布状态**

格式化函数使用 `std::ostringstream` 生成固定文本。`ValidateFinalist` 在调用 `CheckMotionCandidatePath` 前发布：

```cpp
PublishPreflightStatus(
    "controller_preflight",
    frozen->steps.empty() ? 0 : frozen->steps.back().command.step_index,
    FormatControllerPreflightStatus(controller_plan.segments.size()));
```

该状态不能使用 `preflight_complete`，只有控制器返回成功后才发布完成状态。

- [ ] **Step 4: 运行聚焦测试并确认 GREEN**

```bash
catkin_make --pkg letbe tests
devel/lib/letbe/test_preflight_metrics
```

Expected: 全部通过。

- [ ] **Step 5: 提交**

```bash
git add src/letbe/include/letbe/preflight_metrics.h \
        src/letbe/src/preflight_metrics.cpp \
        src/letbe/src/planner_node.cpp \
        src/letbe/test/test_preflight_metrics.cpp
git commit -m "feat: expose controller preflight stage"
```

---

### Task 5: 更新文档并完成全量验证

**Files:**
- Modify: `docs/07-motion-and-j6.md`
- Modify: `docs/10-troubleshooting.md`

**Interfaces:**
- Documents: 两个开关的独立语义、软/硬边界、真实完成日志和失败后重试方式。

- [ ] **Step 1: 更新运行语义**

在 `docs/07-motion-and-j6.md` 明确：

```text
连续角关闭只取消跨步骤连续性、软规划边界和自动解缠；高位 joint_ik 仍可独立开启。抓取/放置 yaw 语义和等价角候选保持不变，J6 硬边界始终有效。
```

- [ ] **Step 2: 更新排障判断**

在 `docs/10-troubleshooting.md` 明确区分：

```text
34 步摘要不是预检完成；只有 preflight_complete 或 executing step 1 才表示将开始运动。controller_preflight 表示控制器仍在校验。预检失败会锁存，修改参数后必须停止并重新启动任务。
```

- [ ] **Step 3: 运行静态与全量验证**

```bash
git diff --check
git diff -- src/letbe/config/app.yaml
catkin_make
catkin_make run_tests
catkin_test_results --verbose
```

Expected:

```text
Summary: 0 errors, 0 failures
```

并确认 `git diff -- src/letbe/config/app.yaml` 只包含用户原有、未暂存的前端配置改动。

- [ ] **Step 4: 提交文档**

```bash
git add docs/07-motion-and-j6.md docs/10-troubleshooting.md
git commit -m "docs: explain independent J6 transfer mode"
```

- [ ] **Step 5: 最终工作树核对**

```bash
git status --short --branch
git log --oneline --max-count=8
```

Expected: 代码与文档提交完整；仅 `src/letbe/config/app.yaml` 保留为用户本地未提交改动。不进行 GitHub 推送，直到用户确认真机验证结果或明确要求上传。
