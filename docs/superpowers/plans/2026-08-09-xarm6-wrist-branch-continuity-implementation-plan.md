# xArm6 Wrist IK Branch Continuity Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Repair controller IK branch flips with a controller-FK-verified, bounded IK retry so the 34-step J6 preflight no longer falsely blocks while all existing joint and J6 safety gates remain fail-closed.

**Architecture:** Add a read-only `SolveFK` service to the public xArm fork, wrap it strictly in `XarmPlanningClient`, and add a ROS-free continuity resolver that performs up to ten total controller IK attempts only after the first result jumps. It never rewrites individual joints. A retried complete solution is used only after controller FK proves pose equivalence; the existing J6 corridor and atomic controller path check remain the final gates.

> **Live-validation correction:** The original candidate formula (`J4+π`, `J5=-J5`, `J6+π`) below was invalidated by controller FK on 2026-08-09: it shifted X by about 116.8 mm. Any older formula-oriented steps in this historical plan are superseded by bounded controller IK retry. The final implementation and verification document are authoritative.

**Tech Stack:** ROS1 Noetic, catkin, C++17 in `letbe`, C++11-compatible xArm driver code, xArm C++ SDK, GoogleTest, Git submodules, GitHub CLI.

## Global Constraints

- Work only in `/home/lhy/xarm_ws/.worktrees/j6-joint-transfer` on `feature/j6-joint-transfer` and the checked-out `src/xarm_ros` fork branch.
- Preserve the user's unstaged `src/letbe/config/app.yaml` change; never stage, rewrite, restore, or format that file in this repair.
- Do not lower or bypass `transfer_motion.max_joint_jump_deg=120`, `j6_control.planning_limit_deg=150`, `hard_limit_deg=180`, or `prediction_margin_deg=20`.
- `transfer_motion.enabled=false` remains the public default.
- Never synthesize a joint solution with a wrist-flip formula. A controller-returned retry is accepted only when controller FK matches every XYZ axis within `0.5 mm` and every wrapped orientation axis within `0.5°`.
- FK failure, malformed data, non-wrist branch jumps, FK mismatch, J6 violation, or controller path rejection must block execution.
- Automated and live diagnostic verification may call IK, FK, topics and parameters, but must not call any motion or suction service.
- Commit the xArm fork first and push it before recording the new root submodule pointer.

---

### Task 1: Add the ROS-Free Wrist Branch Resolver

**Files:**
- Create: `src/letbe/include/letbe/wrist_branch_continuity.h`
- Create: `src/letbe/src/wrist_branch_continuity.cpp`
- Create: `src/letbe/test/test_wrist_branch_continuity.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: `Joint6`, `Pose6`, previous joints, raw controller IK, target pose, the existing maximum J1–J5 jump in radians, and a fakeable `ForwardPoseSolver` callback.
- Produces:

```cpp
struct ForwardPoseCheck {
  bool ok = false;
  Pose6 pose{};
  std::string reason;
};

using ForwardPoseSolver =
    std::function<ForwardPoseCheck(const Joint6& joints)>;

struct WristBranchResult {
  bool ok = false;
  bool repaired = false;
  Joint6 joints{};
  double max_position_error_mm = 0.0;
  double max_orientation_error_rad = 0.0;
  std::string reason;
};

WristBranchResult ResolveContinuousWristBranch(
    const Joint6& previous,
    const Joint6& raw,
    const Pose6& target,
    double max_other_joint_jump_rad,
    const ForwardPoseSolver& solve_fk);
```

- The implementation owns fixed internal tolerances `0.5 mm` and `0.5°`; they are not operator tuning parameters.

- [ ] **Step 1: Register the new test target before production code exists**

Add to `src/letbe/CMakeLists.txt`:

```cmake
catkin_add_gtest(test_wrist_branch_continuity
  test/test_wrist_branch_continuity.cpp)
if(TARGET test_wrist_branch_continuity)
  target_link_libraries(test_wrist_branch_continuity letbe_core)
endif()
```

Add `src/wrist_branch_continuity.cpp` to `letbe_core` only after the RED run in Step 3.

- [ ] **Step 2: Write the captured wrist-flip failing test**

Create the test with helper `Deg`. The first test must use the captured values:

```cpp
TEST(WristBranchContinuityTest, RepairsCapturedJ4J6WristFlipAfterFkProof) {
  const letbe::Joint6 previous{
      Deg(39.86), Deg(9.10), Deg(-25.10),
      Deg(0.85), Deg(16.02), Deg(91.88)};
  const letbe::Joint6 raw{
      Deg(40.09), Deg(30.69), Deg(-58.62),
      Deg(-178.99), Deg(-27.90), Deg(-88.64)};
  const letbe::Pose6 target{
      263.520, 217.880, 122.548, 3.140, 0.0, -0.920};
  int fk_calls = 0;
  const auto result = letbe::ResolveContinuousWristBranch(
      previous, raw, target, Deg(120.0),
      [&](const letbe::Joint6& joints) {
        ++fk_calls;
        EXPECT_NEAR(Deg(1.01), joints[3], Deg(0.02));
        EXPECT_NEAR(Deg(27.90), joints[4], Deg(0.02));
        EXPECT_NEAR(Deg(91.36), joints[5], Deg(0.02));
        return letbe::ForwardPoseCheck{true, target, "controller FK matched"};
      });
  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_TRUE(result.repaired);
  EXPECT_EQ(1, fk_calls);
  EXPECT_NEAR(Deg(1.01), result.joints[3], Deg(0.02));
  EXPECT_NEAR(Deg(91.36), result.joints[5], Deg(0.02));
}
```

Add separate tests that require:

```text
normal J4 delta 5°                    -> raw result, repaired=false, FK calls=0
raw J2 delta 121° and raw J4 delta 5° -> reject as non-wrist jump, FK calls=0
captured wrist flip + FK failure      -> reject
captured wrist flip + XYZ error 0.51  -> reject
captured wrist flip + yaw error 0.51° -> reject with wrapped angle comparison
captured wrist flip + corrected J2 still >120° -> reject before FK
non-finite previous/raw/target        -> reject before FK
```

- [ ] **Step 3: Run RED and confirm the failure is the missing API**

Run:

```bash
source /opt/ros/noetic/setup.bash
source devel/setup.bash
catkin_make run_tests_letbe_gtest_test_wrist_branch_continuity -j2
```

Expected: compilation fails because `letbe/wrist_branch_continuity.h` and `ResolveContinuousWristBranch` do not exist. A syntax error in the test is not an acceptable RED result.

- [ ] **Step 4: Implement the smallest resolver that passes**

Implementation rules:

```cpp
// 1. Reject invalid inputs and non-positive/non-finite max jump.
// 2. If every raw J1-J5 delta is <= max, return raw unchanged and do not call FK.
// 3. If J4 is not one of the over-limit joints, reject as a non-wrist branch jump.
// 4. Build one candidate:
candidate[3] = UnwrapNear(previous[3], raw[3] + kPi);
candidate[4] = -raw[4];
candidate[5] = UnwrapNear(previous[5], raw[5] + kPi);
// 5. Reject if candidate J1-J5 still exceeds max.
// 6. Call FK exactly once; reject on callback failure.
// 7. Compare max per-axis XYZ error and max wrapped roll/pitch/yaw error.
// 8. Return repaired candidate only when both tolerances pass.
```

Use `std::atan2(std::sin(delta), std::cos(delta))` for orientation differences. Do not normalize away J1–J3 changes and do not modify the maximum jump argument.

- [ ] **Step 5: Run GREEN and the existing J6 planner tests**

Run:

```bash
catkin_make run_tests_letbe_gtest_test_wrist_branch_continuity run_tests_letbe_gtest_test_j6_safety_planner -j2
catkin_test_results build/test_results/letbe
```

Expected: new tests and existing J6 tests pass with zero failures.

- [ ] **Step 6: Commit only Task 1 files**

```bash
git add src/letbe/include/letbe/wrist_branch_continuity.h src/letbe/src/wrist_branch_continuity.cpp src/letbe/test/test_wrist_branch_continuity.cpp src/letbe/CMakeLists.txt
git commit -m "fix: resolve FK-proven wrist IK branches"
```

Before committing, verify `git diff --cached --name-only` does not contain `src/letbe/config/app.yaml`.

### Task 2: Add a Read-Only SolveFK Service to the xArm Fork

**Files in `src/xarm_ros`:**
- Create: `xarm_msgs/srv/SolveFK.srv`
- Modify: `xarm_msgs/CMakeLists.txt`
- Create: `xarm_api/include/xarm_api/kinematics_request.h`
- Create: `xarm_api/test/test_kinematics_request.cpp`
- Modify: `xarm_api/include/xarm_api/xarm_driver.h`
- Modify: `xarm_api/src/xarm_driver.cpp`
- Modify: `xarm_api/CMakeLists.txt`
- Modify: `xarm_api/ReadMe.md`

**Interfaces:**
- Consumes: `XArmAPI::get_forward_kinematics(float joints[7], float pose[6])` and current driver `dof_`.
- Produces `/xarm/solve_fk` using exactly:

```text
float32[] joints
---
int16 ret
string message
float32[] pose
```

- Produces pure helper:

```cpp
bool ValidateFiniteVector(const std::vector<float>& values,
                          std::size_t expected_size,
                          const std::string& label,
                          std::string* error);
```

- [ ] **Step 1: Write and register the service definition**

Create `SolveFK.srv` and add it immediately after `SolveIK.srv` in `xarm_msgs/CMakeLists.txt`.

- [ ] **Step 2: Write failing request-validation tests**

`test_kinematics_request.cpp` must cover valid six values, five values, and a six-value vector containing NaN. Error text must include the label and either `exactly 6` or `finite`.

- [ ] **Step 3: Run RED**

```bash
catkin_make run_tests_xarm_api_gtest_test_kinematics_request -j2
```

Expected: target/header/helper missing. Do not implement the helper before observing this failure.

- [ ] **Step 4: Implement validation and SolveFKCB**

Register beside `solve_ik_server_`:

```cpp
solve_fk_server_ = nh_.advertiseService(
    "solve_fk", &XArmDriver::SolveFKCB, this);
```

The callback locks `planning_service_mutex_`, validates `req.joints.size()==dof_` and finite input, copies into `float joints[7]`, calls `get_forward_kinematics`, validates six finite outputs, and returns the controller code/message. It must not call any enable, mode, state, only-check, move, or IO method.

- [ ] **Step 5: Run xArm tests and inspect the schema**

```bash
catkin_make -j2
catkin_make run_tests_xarm_api_gtest_test_kinematics_request run_tests_xarm_api_gtest_test_only_check_session -j2
catkin_test_results build/test_results/xarm_api
rossrv show xarm_msgs/SolveFK
```

Expected: both tests pass and the schema matches this task.

- [ ] **Step 6: Document and commit the fork**

Add the read-only service to `xarm_api/ReadMe.md`, stage exactly the Task 2 files, and commit:

```bash
git -C src/xarm_ros commit -m "feat: expose read-only forward kinematics"
```

Verify the fork worktree is clean before the root records its pointer.

### Task 3: Wrap SolveFK in XarmPlanningClient

**Files:**
- Modify: `src/letbe/include/letbe/xarm_planning_client.h`
- Modify: `src/letbe/src/xarm_planning_client.cpp`
- Modify: `src/letbe/test/test_xarm_planning_client.cpp`

**Interfaces:**
- Consumes: generated `xarm_msgs::SolveFK`.
- Produces `FkResult`, `XarmPlanningCalls::solve_fk`, and `XarmPlanningClient::SolveJoints`:

```cpp
struct FkResult {
  bool ok = false;
  int controller_ret = 0;
  Pose6 pose{};
  std::string message;
};
FkResult SolveJoints(const Joint6& joints) const;
```

- [ ] **Step 1: Write five failing SolveJoints tests**

Extend `BaseCalls()` with a failing `solve_fk`. Cover transport failure, controller `ret=17`, a five-element response, a response containing infinity, and a valid exact six-element response.

- [ ] **Step 2: Run RED**

```bash
catkin_make run_tests_letbe_gtest_test_xarm_planning_client -j2
```

Expected: compilation fails because the FK wrapper API is missing.

- [ ] **Step 3: Implement strict FK wrapping**

Mirror `SolvePose`: request exactly six finite joints, preserve controller failures, and accept only exactly six finite response pose values.

- [ ] **Step 4: Run GREEN**

```bash
catkin_make run_tests_letbe_gtest_test_xarm_planning_client -j2
catkin_test_results build/test_results/letbe
```

- [ ] **Step 5: Commit Task 3**

Stage only the client header, source, and test, then commit:

```bash
git commit -m "feat: wrap controller forward kinematics"
```

### Task 4: Use FK-Proven Continuous IK in Full-Run and Live Planning

**Files:**
- Modify: `src/letbe/src/planner_node.cpp`
- Modify: `src/letbe/test/test_wrist_branch_continuity.cpp`

**Interfaces:**
- Consumes: `XarmPlanningClient::SolvePose`, `SolveJoints`, and `ResolveContinuousWristBranch`.
- Produces private planner helper:

```cpp
WristBranchResult ResolveIkForPath(
    const Pose6& target,
    const Joint6& previous,
    int display_step,
    std::size_t sample_index) const;
```

- [ ] **Step 1: Add a failing joint-identity error test**

In `test_wrist_branch_continuity.cpp`, create a case whose corrected candidate still leaves J2
121° from `previous`. Assert `ok=false` and that `reason` contains `J2`. This requires the resolver
to explain the exact remaining unsafe joint instead of returning a generic error.

- [ ] **Step 2: Run RED**

```bash
catkin_make run_tests_letbe_gtest_test_wrist_branch_continuity -j2
```

Expected: the new reason assertion fails until the production error carries the joint identity.

- [ ] **Step 3: Wire the FK ROS client**

In `PlannerNode::Init()` create:

```cpp
solve_fk_client_ = nh_.serviceClient<xarm_msgs::SolveFK>(
    RobotServiceName(config_.robot.ros_namespace, "solve_fk"));
planning_calls.solve_fk = [this](xarm_msgs::SolveFK* service) {
  return service != nullptr && solve_fk_client_.call(*service);
};
```

Add `ros::ServiceClient solve_fk_client_` beside the existing IK and path-check clients.

- [ ] **Step 4: Implement ResolveIkForPath**

The helper first calls `SolvePose`. If raw IK fails, it returns a failed `WristBranchResult` with
the original message. Otherwise it calls:

```cpp
return ResolveContinuousWristBranch(
    previous, raw.joints, target,
    DegreesToRadians(config_.transfer_motion.max_joint_jump_deg),
    [this](const Joint6& candidate) {
      const FkResult fk = planning_client_->SolveJoints(candidate);
      return ForwardPoseCheck{fk.ok, fk.pose, fk.message};
    });
```

- [ ] **Step 5: Replace raw Cartesian sample handling**

In `BuildKinematicCandidates`, replace the direct `SolvePose` and existing J1–J5 loop with
`ResolveIkForPath` for every sample. Use a 1-based sample counter. A repaired sample logs step,
sample, original and selected J4/J6 degrees, maximum XYZ error and maximum orientation error.
A failure discards only that semantic yaw candidate with the resolver's exact reason.

- [ ] **Step 6: Apply the same resolver to optional joint-transfer endpoints**

In `ConfigureJointTransfer`, resolve pick-lift against `state.joints`, then resolve
place-approach against the repaired lift joints. Pass the repaired pair into `PlanJointTransfer`.
Keep the existing `fallback_before_pick` behavior and never add carrying-state unwind.

- [ ] **Step 7: Run focused planning tests**

```bash
catkin_make run_tests_letbe_gtest_test_wrist_branch_continuity run_tests_letbe_gtest_test_j6_safety_planner run_tests_letbe_gtest_test_xarm_planning_client run_tests_letbe_gtest_test_motion_sequence -j2
catkin_test_results build/test_results/letbe
```

Expected: zero failures and no safety limit changes.

- [ ] **Step 8: Commit planner integration and the root submodule pointer**

Stage `planner_node.cpp`, the resolver test, and `src/xarm_ros`; verify
`src/letbe/config/app.yaml` is absent from the index; commit:

```bash
git commit -m "fix: keep xArm wrist IK on a verified branch"
```

### Task 5: Prove the Fix with Read-Only Live Kinematics

**Files:**
- Create: `docs/verification/2026-08-09-wrist-branch-replay.md`

**Interfaces:**
- Consumes: live `/xarm/solve_ik`, `/xarm/solve_fk`, `/xarm/xarm_states`, and captured step-6 poses.
- Produces: a no-motion evidence record with raw/repaired joints and FK errors.

- [ ] **Step 1: Verify schema and idle state with read operations**

```bash
rossrv show xarm_msgs/SolveIK
rossrv show xarm_msgs/SolveFK
rostopic echo -n 1 /xarm/xarm_states
rosservice list | rg '/xarm/(solve_ik|solve_fk|check_joint_path)'
```

Require `state=2`, `err=0`, and finite feedback. Otherwise skip the live replay and record the
exact reason; do not clear errors or move the robot.

- [ ] **Step 2: Replay captured samples with IK/FK only**

Run an inline diagnostic process that calls SolveIK until it captures the logged bad branch,
then performs at most nine additional IK calls and calls SolveFK for the first complete solution
whose J1–J5 deltas are within120°. Print initial/retried joints plus maximum FK errors. It must
not import or call Move, SetAxis, SetInt16,
VacuumGripperCtrl, or digital-output services.

Expected: selected J4 near `1°`, J6 near `92°`, FK errors within `0.5 mm/0.5°`, no J1–J5
delta over120°, and selection within10 total attempts.

- [ ] **Step 3: Record no-motion evidence**

Write date, controller state, exact service names, raw values, corrected values, FK errors, and
the statement “No motion or suction service was called.” Do not claim formal34-step hardware
success.

- [ ] **Step 4: Commit evidence only**

```bash
git add docs/verification/2026-08-09-wrist-branch-replay.md
git commit -m "test: record wrist branch FK replay"
```

### Task 6: Full Verification, Public Push, and Recursive Clone

**Files:**
- Modify: `docs/verification/2026-08-08-automated-results.md`
- Modify: root `src/xarm_ros` submodule pointer if not already recorded

**Interfaces:**
- Consumes: all completed code and the xArm fork commit.
- Produces: public reachable fork/root commits and fresh automated evidence.

- [ ] **Step 1: Run the complete isolated build and suite**

Run the existing overlay-cleared build/test command in one line:

```bash
env -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH -u ROS_PACKAGE_PATH -u PKG_CONFIG_PATH -u PYTHONPATH -u ROSLISP_PACKAGE_DIRECTORIES -u LUA_PATH -u LUA_CPATH bash --noprofile --norc -c 'source /opt/ros/noetic/setup.bash && source devel/setup.bash && catkin_make -j2 && catkin_make run_tests -j2'
catkin_test_results build/test_results
```

Expected: build exit0 and zero errors/failures/skips. Record the new total rather than assuming392.

- [ ] **Step 2: Run static, index and submodule checks**

```bash
node --check src/letbe/web/calibration_ui/app.js
node --check src/letbe/web/calibration_ui/run.js
git diff --check
git status --short
git submodule status --recursive
```

Expected: only the user's unstaged `src/letbe/config/app.yaml` may remain. Confirm it is absent
from every repair commit.

- [ ] **Step 3: Update automated evidence**

Append the new test total, xArm fork SHA, root SHA, focused wrist tests and no-motion replay to
`docs/verification/2026-08-08-automated-results.md`. Continue to state that physical motion and
payload validation are pending.

- [ ] **Step 4: Push and verify the xArm fork first**

```bash
git -C src/xarm_ros push origin letbe-joint-planning
git ls-remote https://github.com/AlpMp1/xarm_ros.git refs/heads/letbe-joint-planning
```

Expected: remote SHA equals `git -C src/xarm_ros rev-parse HEAD`.

- [ ] **Step 5: Commit final evidence and push root main**

Stage only the verification document and submodule pointer; check the staged list; then:

```bash
git commit -m "docs: verify wrist branch continuity fix"
git push origin HEAD:main
```

- [ ] **Step 6: Verify public recursive checkout**

```bash
clone_tmp=$(mktemp -d /tmp/xarm6-wrist-fix-clone.XXXXXX)
git clone --recurse-submodules https://github.com/AlpMp1/xarm6-tetris-letbe.git "$clone_tmp/xarm6-tetris-letbe"
git -C "$clone_tmp/xarm6-tetris-letbe" submodule status --recursive
```

Expected: public root main and xArm fork resolve to the pushed commits and include `SolveFK.srv`.

- [ ] **Step 7: Stop before physical motion**

Report software and no-motion verification separately. Require a clear workcell, reachable
emergency stop, empty suction tool and visible cable slack before the user presses Enter again.
Resume at the empty-load low-speed ladder; do not mark hardware acceptance complete.
