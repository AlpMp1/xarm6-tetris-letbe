# Global J6 Continuity Planning Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace greedy per-step J6 selection with a deterministic full-run planner that can revise earlier equivalent-angle choices, regenerate IK after a predicted unwind, freeze the accepted 34-step plan, and expose `j6_control/continuity_enabled` as the frontend continuity master switch.

**Architecture:** Add a ROS-free bounded beam-search engine whose transition provider is injected by `planner_node`. The node expands each detected command from a predicted joint/pose state, including a controller-FK-derived pre-pick unwind state and per-step `joint_ik` to Cartesian fallback, then executes the frozen result without semantic replanning. Existing status messages carry preflight progress/result to the UI, and a one-attempt latch prevents camera frames from restarting a rejected run.

**Tech Stack:** ROS1 Noetic, catkin, C++17, OpenCV value types already used by `RobotCommand`, xArm controller IK/FK/check-only services, GoogleTest, vanilla browser JavaScript.

## Global Constraints

- Work only in `/home/lhy/xarm_ws/.worktrees/j6-joint-transfer` on `feature/j6-joint-transfer`.
- Preserve the user's unstaged `src/letbe/config/app.yaml` change; never stage, restore, reformat, or overwrite it.
- Do not change the configured J6 centre, planning limit, hard limit, prediction margin, transfer speed, acceleration, or maximum joint jump.
- `j6_control/continuity_enabled` is the only continuity master key; do not add a duplicate `enabled` field.
- Turning continuity off disables equivalent-yaw selection, global continuity optimization, and automatic unwind, but never disables hard-limit, feedback, path, or arrival safety checks.
- An unwind is legal only before suction, while empty, at safe height. Predicted unwind pose must come from controller FK; changing only `predicted_joints[5]` while retaining the old pose is forbidden.
- `joint_ik` fallback is decided before suction and applies only to the unsafe step. A later step must try `joint_ik` again.
- Preflight must freeze semantic yaw, unwind choice, transfer mode, and transfer joints. Execution must not silently select another semantic candidate.
- No motion or suction service may be called by automated tests.
- Each production behaviour starts with a failing test and a verified RED run.

---

### Task 1: Add a Deterministic Bounded Run Search

**Files:**
- Create: `src/letbe/include/letbe/j6_run_search.h`
- Create: `src/letbe/src/j6_run_search.cpp`
- Create: `src/letbe/test/test_j6_run_search.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes the initial predicted pose/joints, command count, beam width, and a fakeable transition expander.
- Produces one immutable sequence of concrete commands and predicted joint paths.

```cpp
struct J6RunSearchState {
  std::size_t next_step = 0;
  Pose6 pose{};
  Joint6 joints{};
  std::size_t unwind_count = 0;
  std::size_t cartesian_fallback_count = 0;
  double maximum_absolute_j6_rad = 0.0;
  double total_j6_travel_rad = 0.0;
  double total_joint_travel_rad = 0.0;
};

struct J6RunTransition {
  RobotCommand command;
  Pose6 final_pose{};
  Joint6 final_joints{};
  std::vector<Joint6> checked_path;
  bool unwind_before = false;
  bool cartesian_fallback = false;
  std::size_t semantic_index = 0;
  double maximum_absolute_j6_rad = 0.0;
  double j6_travel_rad = 0.0;
  double joint_travel_rad = 0.0;
};

struct J6RunExpansion {
  std::vector<J6RunTransition> transitions;
  std::vector<std::string> rejection_reasons;
};

using J6RunTransitionExpander = std::function<
    J6RunExpansion(std::size_t step_index,
                   const J6RunSearchState& state)>;

using J6RunProgressCallback = std::function<void(
    std::size_t completed_steps,
    std::size_t command_count,
    std::size_t expanded_states)>;

struct FrozenJ6RunPlan {
  bool ok = false;
  std::vector<J6RunTransition> steps;
  J6RunSearchState final_state;
  std::size_t deepest_step = 0;
  std::size_t expanded_states = 0;
  std::string reason;
};

FrozenJ6RunPlan SearchJ6Run(
    const Pose6& initial_pose,
    const Joint6& initial_joints,
    std::size_t command_count,
    std::size_t beam_width,
    const J6RunTransitionExpander& expand,
    const J6RunProgressCallback& progress = {});
```

- [ ] **Step 1: Register the missing test target**

Add `src/j6_run_search.cpp` to `letbe_core` only after the RED run. Register:

```cmake
catkin_add_gtest(test_j6_run_search test/test_j6_run_search.cpp)
if(TARGET test_j6_run_search)
  target_link_libraries(test_j6_run_search letbe_core)
endif()
```

- [ ] **Step 2: Write the global-choice regression test**

The fake expander must create two step-0 choices. Choice `semantic_index=0` has lower immediate J6 travel but returns no transition at step 1. Choice `semantic_index=1` costs more at step 0 and exposes a safe step-1 transition. Assert that `SearchJ6Run(..., 2, 8, expand)` succeeds and selects semantic indices `{1, 0}`. Also assert `expanded_states` is bounded and the expander is called for both step-0 descendants.

Add independent tests for:

```text
beam_width=0                              -> fail before calling expander
expander returns no root transition       -> ok=false, deepest_step=0
identical inputs and transitions          -> identical selected semantic indices
equal feasibility, fewer fallbacks        -> fewer fallbacks wins
equal fallbacks, fewer unwinds             -> fewer unwinds wins
equal counts, lower maximum |J6-centre|   -> lower boundary exposure wins
equal boundary exposure, lower J6 travel  -> lower J6 travel wins
non-finite transition state or cost       -> transition rejected
checked_path empty                        -> transition rejected
beam width 2 across 34 layers             -> expanded state count remains bounded
34-layer success                          -> progress callback receives 1..34
```

Add a deterministic seeded loop over at least 100 generated candidate graphs. For every successful result, assert the plan has exactly the requested length, every stored joint sample is finite, and every absolute J6 sample remains strictly below the fixture's planning and hard limits. The generator seed must be a fixed literal so failures reproduce exactly.

- [ ] **Step 3: Run RED**

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
catkin_make run_tests_letbe_gtest_test_j6_run_search -j2
```

Expected: compilation fails because `letbe/j6_run_search.h` or `SearchJ6Run` does not exist. Test syntax failures do not count.

- [ ] **Step 4: Implement the minimum deterministic search**

For each layer:

```cpp
for (const SearchNode& node : beam) {
  const J6RunExpansion expansion = expand(layer, node.state);
  for (J6RunTransition transition : expansion.transitions) {
    // Validate finite state, finite non-negative costs, nonempty checked_path.
    // Append transition, update cumulative state and rank.
  }
}
// Stable-sort by the lexicographic rank specified below.
// Deduplicate equivalent terminal states, then retain beam_width entries.
```

Rank by:

```cpp
std::tuple{
  cartesian_fallback_count,
  unwind_count,
  maximum_absolute_j6_rad,
  total_j6_travel_rad,
  total_joint_travel_rad,
  semantic_index_sequence
};
```

Deduplicate using `next_step`, `command.transfer_mode`, and each terminal joint rounded to `0.5°`. Retain the first ranked state for each key. If a layer is empty, return the layer index and aggregate the non-empty `J6RunExpansion::rejection_reasons`; never return a partial plan as successful.

- [ ] **Step 5: Run GREEN and existing planner tests**

```bash
catkin_make run_tests_letbe_gtest_test_j6_run_search run_tests_letbe_gtest_test_j6_safety_planner -j2
catkin_test_results build/test_results/letbe
```

Expected: both test targets pass with zero failures.

- [ ] **Step 6: Commit Task 1 only**

```bash
git add src/letbe/include/letbe/j6_run_search.h \
        src/letbe/src/j6_run_search.cpp \
        src/letbe/test/test_j6_run_search.cpp \
        src/letbe/CMakeLists.txt
git diff --cached --name-only
git commit -m "feat: search complete J6 runs globally"
```

The staged list must not contain `src/letbe/config/app.yaml`.

### Task 2: Make Continuity-Off a True Master Switch

**Files:**
- Modify: `src/letbe/src/j6_safety_planner.cpp`
- Modify: `src/letbe/test/test_j6_safety_planner.cpp`

**Interfaces:**
- Keeps existing `SelectJ6Step(...)` and `PlanJ6Run(...)` signatures for compatibility.
- Changes only the disabled-mode rule: candidate position zero remains the sole yaw candidate and `kUnwindThenReplan` is impossible when `continuity_enabled=false`.

- [ ] **Step 1: Write the failing master-switch safety test**

Extend `ContinuitySwitchKeepsTheBaselineCandidate` or add a focused test:

```cpp
TEST(J6SafetyPlannerTest, ContinuityMasterSwitchSuppressesAutomaticUnwind) {
  J6ControlConfig disabled = SafetyConfig();
  disabled.continuity_enabled = false;
  disabled.auto_unwind_enabled = true;
  Joint6 current{};
  current[5] = Deg(140.0);

  const J6StepDecision decision = Select(
      current, {Candidate(0, {-140.0}), Candidate(1, {0.0})},
      true, 0.0, false, disabled);

  EXPECT_NE(decision.code, J6DecisionCode::kUnwindThenReplan);
  EXPECT_NE(decision.code, J6DecisionCode::kUseCandidate);
}
```

Keep and strengthen the existing hard-limit test with `continuity_enabled=false` so a current J6 of exactly `hard_limit_deg` still returns `kHardLimit`.

- [ ] **Step 2: Run RED**

```bash
catkin_make run_tests_letbe_gtest_test_j6_safety_planner -j2
```

Expected: the new test fails because current code still enters the automatic-unwind branch.

- [ ] **Step 3: Implement the single gating rule**

Change the unwind condition to require all of:

```cpp
j6_config.continuity_enabled &&
!carrying &&
j6_config.auto_unwind_enabled &&
!candidates.empty()
```

Do not gate configuration validation, feedback validation, planning-corridor checks, hard-limit checks, or J1-J5 jump checks.

- [ ] **Step 4: Run GREEN**

```bash
catkin_make run_tests_letbe_gtest_test_j6_safety_planner -j2
catkin_test_results build/test_results/letbe
```

- [ ] **Step 5: Commit Task 2 only**

```bash
git add src/letbe/src/j6_safety_planner.cpp \
        src/letbe/test/test_j6_safety_planner.cpp
git commit -m "fix: make continuity switch control unwind"
```

### Task 3: Expand and Freeze the Full Run in PlannerNode

**Files:**
- Create: `src/letbe/include/letbe/preflight_attempt_latch.h`
- Create: `src/letbe/test/test_preflight_attempt_latch.cpp`
- Modify: `src/letbe/src/planner_node.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**

```cpp
class PreflightAttemptLatch {
 public:
  bool TryBegin();
  void Reset();
  bool attempted() const;
};
```

Within `PlannerNode`, replace `bool PreflightRun(...)` with:

```cpp
FrozenJ6RunPlan PreflightRun(
    const std::vector<RobotCommand>& commands) const;

std::vector<J6RunTransition> ExpandRunStep(
    const std::vector<RobotCommand>& commands,
    std::size_t command_index,
    const J6RunSearchState& state) const;

bool ExecuteFrozenStep(const J6RunTransition& step);
```

`ExpandRunStep` owns all robot-service-dependent work. The ROS-free search engine only ranks returned transitions.

- [ ] **Step 1: Write the failing one-attempt latch tests**

Register `test_preflight_attempt_latch` linked with `letbe_core`. Tests must assert:

```text
first TryBegin()           -> true
second TryBegin()          -> false
Reset(); next TryBegin()   -> true
```

- [ ] **Step 2: Run RED for the missing latch**

```bash
catkin_make run_tests_letbe_gtest_test_preflight_attempt_latch -j2
```

Expected: missing header/type failure.

- [ ] **Step 3: Implement and pass the latch test**

Keep the class header-only with one private `bool attempted_ = false`; no threading primitive is required because `ImageCallback` is served by the node's single ROS spin thread.

```bash
catkin_make run_tests_letbe_gtest_test_preflight_attempt_latch -j2
```

- [ ] **Step 4: Replace greedy preflight with transition expansion**

For each search state, `ExpandRunStep` performs these operations in order:

1. Validate predicted state and select the source command.
2. Build direct candidates from `state.pose` and `state.joints`.
3. If continuity and automatic unwind are enabled, construct `unwind_joints` by changing only J6, call `planning_client_->SolveJoints(unwind_joints)`, and build a second candidate set from the returned FK pose and `unwind_joints`.
4. Evaluate every candidate independently by calling `SelectJ6Step` with a one-element candidate vector and a local config copy whose `auto_unwind_enabled=false`. This retains feedback, planning-corridor, hard-limit, and J1-J5 jump validation without allowing the helper to choose a local unwind. Pass every safe result to global search rather than asking `SelectJ6Step` to rank the whole candidate set.
5. Resolve a concrete command with `ResolveCandidateCommand`.
6. Try `ConfigureJointTransfer` against the predicted state. If it fails safely before suction and fallback is enabled, keep the transition as `cartesian_fallback`; otherwise discard it.
7. Record the fully rebased checked path, final pose from `BuildPickPlaceWaypoints(...).back()`, final joints, costs, semantic index, unwind flag, transfer mode, and precomputed transfer joints.

When continuity is disabled, expand only semantic candidate position zero, never create an unwind state, and still validate the legacy path against planning and hard limits.

Use `kJ6RunBeamWidth = 8`; this retains alternative semantic/unwind branches without multiplying the measured single-path controller-service time by 30. Pass a progress callback to `SearchJ6Run` that publishes an `ExecutionStatus` with segment `preflight`, `step_index` equal to the deepest completed layer, and a message containing `整轮预检中 N/34` after each layer.

- [ ] **Step 5: Freeze the plan and remove live semantic replanning**

In `ImageCallback`:

```cpp
if (!preflight_attempt_latch_.TryBegin()) {
  return;
}
const FrozenJ6RunPlan frozen = PreflightRun(result.commands);
if (!frozen.ok) {
  PublishPreflightFailure(frozen);
  return;
}
PublishPreflightSuccess(frozen);
for (const J6RunTransition& step : frozen.steps) {
  if (!ExecuteFrozenStep(step)) {
    // Existing timing failure and safe-stop behaviour.
    return;
  }
}
```

`PublishPreflightSuccess` uses segment `preflight_complete` and reports the frozen plan's unwind count, Cartesian fallback count, maximum J6 distance from centre, and expanded-state count. `PublishPreflightFailure` uses segment `preflight_failed`, the deepest one-based step, and the aggregated rejection reason.

`ExecuteFrozenStep` must:

1. read and validate fresh live state;
2. execute the planned unwind before suction when `unwind_before=true`;
3. read and validate feedback again after unwind;
4. run `CheckSelectedPath(step.checked_path, ...)` when controller check-only is enabled;
5. call `CallMoveOnce(step.command)` without calling `BuildKinematicCandidates`, `SelectJ6Step`, or `ConfigureJointTransfer` again.

Delete or stop calling `PrepareStepFromLiveFeedback`. Retain its useful live-feedback rejection messages in `ExecuteFrozenStep`. Do not mutate `step.command` during execution.

- [ ] **Step 6: Add captured regression coverage through a fake transition provider**

Extend `test_j6_run_search.cpp` with a 34-step fixture named `CapturedLateDeadEndCanReviseEarlierChoice`. Its fake provider must model:

- the locally cheapest branch reaching step 25 with no transition;
- an earlier equivalent-angle choice reaching all 34 steps;
- a separate step whose joint transfer is absent but Cartesian fallback exists;
- at least one unwind transition whose predicted pose is distinct from the pre-unwind pose.

Assert 34 frozen steps, at least one unwind, exactly one Cartesian fallback, and every stored joint sample strictly inside `Deg(180.0)` and `Deg(150.0)` for the configured fixture.

- [ ] **Step 7: Build and run focused tests**

```bash
catkin_make -DCATKIN_ENABLE_TESTING=ON --pkg letbe -j2
catkin_make run_tests_letbe_gtest_test_j6_run_search \
            run_tests_letbe_gtest_test_preflight_attempt_latch \
            run_tests_letbe_gtest_test_j6_safety_planner \
            run_tests_letbe_gtest_test_wrist_branch_continuity \
            run_tests_letbe_gtest_test_xarm_planning_client \
            run_tests_letbe_gtest_test_motion_sequence -j2
catkin_test_results build/test_results/letbe
```

Expected: all listed targets pass with zero failures. No test calls a live motion service.

- [ ] **Step 8: Commit Task 3 only**

```bash
git add src/letbe/include/letbe/preflight_attempt_latch.h \
        src/letbe/test/test_preflight_attempt_latch.cpp \
        src/letbe/src/planner_node.cpp \
        src/letbe/CMakeLists.txt
git commit -m "fix: freeze globally planned J6 runs"
```

### Task 4: Expose the Master Switch and Preflight State in the Frontend

**Files:**
- Modify: `src/letbe/src/calibration_ui_node.cpp`
- Modify: `src/letbe/web/calibration_ui/run.html`
- Modify: `src/letbe/web/calibration_ui/run.js`
- Create: `src/letbe/test/test_calibration_ui_j6_controls.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- `/api/run/config` continues returning `j6_control/continuity_enabled`; no API key changes.
- The UI adds `#continuityPlanState` and disables dependent inputs while the master is off.

- [ ] **Step 1: Write source-contract tests before changing the UI**

Register the test with compile definitions for the three source paths:

```cmake
target_compile_definitions(test_calibration_ui_j6_controls PRIVATE
  LETBE_UI_NODE_SOURCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/src/calibration_ui_node.cpp"
  LETBE_RUN_HTML_PATH="${CMAKE_CURRENT_SOURCE_DIR}/web/calibration_ui/run.html"
  LETBE_RUN_JS_PATH="${CMAKE_CURRENT_SOURCE_DIR}/web/calibration_ui/run.js")
```

The test reads those files and requires:

```text
field label contains 连续角总开关
field help states equivalent-angle/global-plan/automatic-unwind ownership
run.html contains id="continuityPlanState"
run.js contains updateContinuityControls
all automatic-unwind inputs are disabled when master is false
renderRobotSafety writes a continuity-off message while retaining hard-limit text
```

- [ ] **Step 2: Run RED**

```bash
catkin_make run_tests_letbe_gtest_test_calibration_ui_j6_controls -j2
```

Expected: the target fails because the new label, state element, and dependency function are absent.

- [ ] **Step 3: Implement the UI dependency and status row**

Change the config field to:

```cpp
{"J6 安全与连续角", "j6_control/continuity_enabled",
 "连续角总开关",
 "控制等价角选择、整轮连续角规划和吸取前自动解缠；关闭后硬限位保护仍开启。", {}}
```

Add a row to the J6 status grid:

```html
<span>连续角规划</span><strong id="continuityPlanState">-</strong>
```

Implement:

```javascript
function updateContinuityControls() {
  const master = fieldInput("j6_control/continuity_enabled");
  const dependentPaths = [
    "j6_control/auto_unwind_enabled",
    "j6_control/unwind_target_deg",
    "j6_control/unwind_speed_deg_s",
    "j6_control/unwind_acc_deg_s2",
    "j6_control/unwind_tolerance_deg",
    "j6_control/unwind_timeout_sec",
  ];
  dependentPaths.forEach((path) => {
    const input = fieldInput(path);
    if (input) input.disabled = !!master && !master.checked;
  });
}
```

Attach it after `renderParams(data)` and to the master's `change` event. `renderRobotSafety` displays:

```text
master off -> 连续角已关闭（硬限位保护开启）
segment preflight -> state.message
preflight success/failure -> state.message
otherwise -> 已开启，等待整轮预检
```

Do not disable `j6_control/safety_enabled`, limit fields, or high-level transfer fields when continuity is off.

- [ ] **Step 4: Run GREEN and configuration tests**

```bash
catkin_make run_tests_letbe_gtest_test_calibration_ui_j6_controls \
            run_tests_letbe_gtest_test_runtime_config_writer \
            run_tests_letbe_gtest_test_j6_runtime_config \
            run_tests_letbe_gtest_test_runtime_status_json -j2
catkin_test_results build/test_results/letbe
```

- [ ] **Step 5: Commit Task 4 only**

```bash
git add src/letbe/src/calibration_ui_node.cpp \
        src/letbe/web/calibration_ui/run.html \
        src/letbe/web/calibration_ui/run.js \
        src/letbe/test/test_calibration_ui_j6_controls.cpp \
        src/letbe/CMakeLists.txt
git commit -m "feat: expose continuity master control"
```

### Task 5: Full Verification and Safe Handoff

**Files:**
- Create: `docs/verification/2026-08-09-global-j6-continuity-planning.md`

- [ ] **Step 1: Run a clean workspace build and all automated tests**

```bash
cd /home/lhy/xarm_ws/.worktrees/j6-joint-transfer
env -u CMAKE_PREFIX_PATH \
    -u LD_LIBRARY_PATH \
    -u ROS_PACKAGE_PATH \
    -u PKG_CONFIG_PATH \
    -u PYTHONPATH \
    -u ROSLISP_PACKAGE_DIRECTORIES \
    -u LUA_PATH \
    -u LUA_CPATH \
    bash --noprofile --norc -c '
      source /opt/ros/noetic/setup.bash
      source devel/setup.bash
      catkin_make -DCATKIN_ENABLE_TESTING=ON -j2
      catkin_make run_tests -j2
      catkin_test_results build/test_results
    '
```

Expected: build success and zero test failures/errors.

- [ ] **Step 2: Run read-only ROS configuration checks**

With the frontend and xArm driver running, save the switch once enabled and once disabled, start a vision-check runtime, and verify propagation without pressing the execution-confirmation key or calling a motion service:

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
rosparam get /planner_node/j6_control/continuity_enabled
rosparam get /planner_node/j6_control/safety_enabled
rosparam get /planner_node/transfer_motion/enabled
```

Record that the master value matches the frontend save, that safety remains true with continuity false, and that the UI displays `连续角已关闭（硬限位保护开启）`. Preflight progress/result is covered by the ROS-free progress-callback and runtime-status tests; this read-only step must not claim to run motion preflight because the current `dry_run` path intentionally skips robot planning services.

- [ ] **Step 3: Inspect the final diff and preserved user configuration**

```bash
git status --short
git diff --check
git diff origin/main...HEAD --stat
git diff -- src/letbe/config/app.yaml
```

The final `app.yaml` diff must still be the user's pre-existing unstaged change. It must not appear in any task commit.

- [ ] **Step 4: Write the verification report**

Record exact commands, pass counts, the captured late-dead-end regression result, master-switch behaviour, fallback result, and the remaining real-arm validation sequence:

```text
1. empty-tool full-run execution at reduced speed with controller check-only enabled
2. short pick/place subset
3. complete required run
```

State explicitly that automated tests and read-only integration do not prove physical clearance.

- [ ] **Step 5: Commit verification evidence**

```bash
git add docs/verification/2026-08-09-global-j6-continuity-planning.md
git commit -m "docs: verify global J6 continuity planning"
```

- [ ] **Step 6: Request code review before real-arm motion**

Use `superpowers:requesting-code-review` against the complete implementation diff. Address any safety or spec-compliance finding before presenting real-arm launch commands.
