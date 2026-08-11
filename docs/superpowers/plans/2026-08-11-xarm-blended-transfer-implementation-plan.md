# xArm6 Blended Transfer Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace stop-and-wait joint transfer with controller-native `move_jointb -> move_lineb` blending while preserving per-step Cartesian fallback and post-submission STOP safety.

**Architecture:** `XarmPlanningClient` owns the two-command submission transaction and final Cartesian arrival monitoring. `motion_sequence` exposes one `transfer_to_contact` segment so suction release cannot occur before the blended transaction reaches the exact contact pose. `move_service_node` selects a live IK candidate, checks it before submission, and otherwise invokes the same two-point Cartesian transaction.

**Tech Stack:** ROS Noetic, C++17, xarm_msgs services, GoogleTest, JavaScript UI tests, catkin.

## Global Constraints

- Reuse `transfer_motion/enabled` as the only master switch.
- Default joint speed is 80 deg/s, acceleration 180 deg/s², and blend radius 10 mm.
- Blend radius is configurable in [0, 25] mm; final contact radius is always 0.
- A failure before any command submission may fall back; a failure after the first accepted command must STOP and preserve suction.
- Disabled mode must not call `move_jointb` and must keep immediate execution authorization behavior.
- Do not change vision, calibration, strategy, target geometry, or suction timing.
- Preserve the operator's uncommitted 60 deg/s local value in `config/app.yaml`.

---

### Task 1: Blended transaction API

**Files:**
- Modify: `src/letbe/include/letbe/xarm_planning_client.h`
- Modify: `src/letbe/src/xarm_planning_client.cpp`
- Modify: `src/letbe/test/test_xarm_planning_client.cpp`

**Interfaces:**
- Consumes: `Joint6`, `Pose6`, `RobotStateSnapshot`, xArm `Move` service callbacks.
- Produces: `MotionResult MoveJointToCartesianBlend(const Joint6&, const Pose6&, const BlendedMotionParameters&) const` and `MotionResult MoveCartesianToCartesianBlend(const Pose6&, const Pose6&, const CartesianBlendParameters&) const`.

- [ ] Write failing tests proving joint request conversion, command order, configured first radius, zero final radius, and final-pose arrival.
- [ ] Run `catkin_make run_tests_letbe_gtest_test_xarm_planning_client` and confirm the new API is absent.
- [ ] Add `move_joint_blended` and `move_line_blended` injected callbacks plus parameter structs.
- [ ] Implement validation, two-command submission, final Cartesian arrival monitoring, and response detail preservation.
- [ ] Add failing tests for first-command failure, second-command failure, feedback timeout, controller error, and STOP failure wording.
- [ ] Implement the rule that any failure after the first accepted command calls STOP exactly once and never reports success.
- [ ] Remove the obsolete synchronous `MoveJoints` API and joint-arrival option.
- [ ] Run the focused test target and confirm all tests pass.
- [ ] Commit the independently passing transaction API and tests.

### Task 2: One transfer-to-contact sequence segment

**Files:**
- Modify: `src/letbe/include/letbe/motion_sequence.h`
- Modify: `src/letbe/src/motion_sequence.cpp`
- Modify: `src/letbe/test/test_motion_sequence.cpp`

**Interfaces:**
- Consumes: transfer candidates, `poses[3]` place approach, `poses[4]` exact contact.
- Produces: `MoveTransferToContactFn` returning `TransferMotionResult`.

- [ ] Write a failing test expecting `pick_lift -> transfer_to_contact -> suction_off` with no separate `place_contact` callback.
- [ ] Run the focused motion-sequence test and confirm failure for the old callback contract.
- [ ] Replace `MoveTransferFn` with a callback accepting candidates, approach pose, and contact pose.
- [ ] Replace the old transfer plus place-contact segments with one carrying segment named `transfer_to_contact`.
- [ ] Add a failing test proving suction remains on when the blended transaction fails.
- [ ] Implement minimal failure propagation and run all motion-sequence tests.
- [ ] Commit the independently passing sequence contract and tests.

### Task 3: Runtime configuration and front end

**Files:**
- Modify: `src/letbe/include/letbe/runtime_config.h`
- Modify: `src/letbe/src/runtime_config.cpp`
- Modify: `src/letbe/src/runtime_config_writer.cpp`
- Modify: `src/letbe/config/app.yaml`
- Modify: `src/letbe/src/calibration_ui_node.cpp`
- Modify: `src/letbe/web/calibration_ui/run.js`
- Modify: `src/letbe/test/test_transfer_runtime_config.cpp`
- Modify: `src/letbe/test/test_runtime_config_writer.cpp`
- Modify: `src/letbe/test/test_calibration_ui_transfer_controls.cpp`
- Modify: `src/letbe/test/test_public_repository_contract.cpp`

**Interfaces:**
- Produces: `TransferMotionConfig::blend_radius_mm` with default 10.0 and validation [0, 25].
- Removes: `TransferMotionConfig::joint_tolerance_deg` and its UI/writer paths.

- [ ] Update tests first to require `blend_radius_mm`, reject values below 0 or above 25, and reject the removed UI field.
- [ ] Run focused config/UI tests and confirm expected failures.
- [ ] Implement config structure, ROS loading, validation, persistence allowlist, UI JSON serialization, field metadata, dependency disabling, and JavaScript range checks.
- [ ] Update `app.yaml` comments and field list while preserving its local `joint_speed_deg_s: 60` value.
- [ ] Run focused config/UI tests and confirm they pass.
- [ ] Commit configuration and UI changes without overwriting the operator's speed choice.

### Task 4: ROS executor integration and observability

**Files:**
- Modify: `src/letbe/src/move_service_node.cpp`
- Modify: `src/letbe/src/planner_node.cpp`
- Modify: `src/letbe/README.md`
- Modify: `README.md`

**Interfaces:**
- Consumes: `/xarm/move_jointb`, `/xarm/move_lineb`, `/xarm/check_joint_path`, `/xarm/set_state`, `/xarm/xarm_states`.
- Produces: `transfer_mode=joint_blended|cartesian_fallback` and transfer-to-contact timing.

- [ ] Add/update source-contract tests first to require `move_jointb`, the master-switch guard, and zero-radius final contact submission.
- [ ] Run the contract test and confirm failure against the old node.
- [ ] Wire both blended service clients and inject them into `XarmPlanningClient`; keep `/xarm/wait_for_finish=false` before queue submission.
- [ ] Refactor the runtime callback to select/check candidates only before submission, invoke joint blend on success, and invoke two-point Cartesian blend otherwise.
- [ ] Record mode, reason, speed, acceleration, radius, timing, and J6 endpoints without claiming high-waypoint arrival.
- [ ] Update operator documentation and staged real-machine test instructions.
- [ ] Run focused tests, then `catkin_make -DCATKIN_ENABLE_TESTING=ON`, `catkin_make run_tests`, and inspect test results.
- [ ] Run `git diff --check` and verify only the operator's intended local speed value remains uncommitted from before this feature.
- [ ] Commit the ROS integration and documentation after full verification.
