# Brown T Center Reference Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox syntax for tracking.

**Goal:** Make the BROWN T piece use the whole-piece center as its stable grasp and placement reference while preserving legacy fallback and keeping T yaw equivalence disabled.

**Architecture:** Extend the existing `strategy.reference_point_mode` stable-reference system with `stable_brown_enabled`. Update target detection, placement reference selection, command metadata, reports, config, docs, and focused gtests consistently.

**Tech Stack:** ROS1 Noetic, C++17, OpenCV, catkin, gtest, YAML loaded through rosparam.

---

## File Structure

- Modify `letbe/include/letbe/runtime_config.h`: add `stable_brown_enabled`.
- Modify `letbe/src/runtime_config.cpp`: load and summarize `stable_brown_enabled`.
- Modify `letbe/config/app.yaml`: default-enable the BROWN switch and update reference-point/yaw comments.
- Modify `letbe/src/target.cpp`: include BROWN in stable selection and return canonical `(150.0, 100.0)` for BROWN stable grasp.
- Modify `letbe/src/strategy.cpp`: select four-cell average center for BROWN stable placement in required and advanced solvers.
- Modify `letbe/src/vision_pipeline.cpp`: include BROWN in stable-reference awareness while leaving `brown_equivalence_deg` at `0.0`.
- Modify `letbe/src/vision_report_capture_node.cpp`: include BROWN switch in report config snapshots.
- Modify `letbe/bd/STABLE_REFERENCE_POINTS.md`: document BROWN T center behavior and rollback switch.
- Modify `letbe/test/test_z_shape_reference_points.cpp`: extend focused tests to cover BROWN/T.

## Task 1: Add Failing Tests

**Files:**
- Modify: `letbe/test/test_z_shape_reference_points.cpp`

- [x] **Step 1: Add BROWN target detector tests**

Extend the existing synthetic coded-piece tests with BROWN status codes `58`
and `23`. With `reference_point_mode = kStable` and
`stable_brown_enabled = true`, assert selected BROWN pick points project back to
canonical `(150.0, 100.0)`.

- [x] **Step 2: Add BROWN fallback test**

Disable `stable_brown_enabled` and assert BROWN uses its legacy pick point.

- [x] **Step 3: Add BROWN placement tests**

Extend required and advanced strategy placement checks so BROWN placements use
`center_board_x/y` when stable BROWN is enabled.

- [x] **Step 4: Add yaw equivalence guard test**

Assert `YawContinuityConfig().brown_equivalence_deg == 0.0`.

- [x] **Step 5: Run red verification**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_z_shape_reference_points
```

Expected before implementation: compile failure because
`StrategyConfig::stable_brown_enabled` does not exist.

## Task 2: Implement Config and Runtime Surfaces

**Files:**
- Modify: `letbe/include/letbe/runtime_config.h`
- Modify: `letbe/src/runtime_config.cpp`
- Modify: `letbe/config/app.yaml`
- Modify: `letbe/src/vision_report_capture_node.cpp`

- [x] **Step 1: Add config field**

Add this field to `StrategyConfig`:

```cpp
bool stable_brown_enabled = true;
```

- [x] **Step 2: Load rosparam**

Read this key in `LoadConfig()` near the existing stable color params:

```text
strategy/stable_brown_enabled
```

- [x] **Step 3: Update operator-facing config**

Add `stable_brown_enabled: true` to `config/app.yaml`, update comments to state
BROWN T uses whole-rectangle center in stable mode, and keep
`brown_equivalence_deg: 0.0` documented as intentional.

- [x] **Step 4: Update summaries**

Add BROWN to `DescribeConfig()` stable refs and to the vision report config
snapshot.

## Task 3: Implement BROWN Center References

**Files:**
- Modify: `letbe/src/target.cpp`
- Modify: `letbe/src/strategy.cpp`
- Modify: `letbe/src/vision_pipeline.cpp`

- [x] **Step 1: Update stable-reference switches**

Include `PieceColor::BROWN` in every local `StableReferenceEnabledForColor()`
switch.

- [x] **Step 2: Add BROWN stable grasp center**

In `StableCanonicalPickPoint()`, return:

```cpp
cv::Point2d(150.0, 100.0)
```

for BROWN.

- [x] **Step 3: Add BROWN stable placement center**

In both required and advanced `choose_reference()` lambdas, include BROWN in
the average-reference branch with ORANGE, RED, GREEN, and BLUE.

- [x] **Step 4: Keep T yaw equivalence unchanged**

Do not change `YawContinuityConfig::brown_equivalence_deg`; it stays `0.0`.

## Task 4: Docs and Verification

**Files:**
- Modify: `letbe/bd/STABLE_REFERENCE_POINTS.md`
- All modified source files.

- [x] **Step 1: Update stable reference docs**

Document BROWN T stable behavior:

```text
BROWN T:
  pick = whole 300x200 bounding rectangle center [150, 100]
  place = final four-cell average center
  yaw = no 180-degree equivalence
```

- [x] **Step 2: Run focused regression test**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_z_shape_reference_points
```

Expected: exit 0.

- [x] **Step 3: Build package**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
```

Expected: exit 0.

- [x] **Step 4: Run package tests**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe
catkin_test_results build/test_results/letbe
```

Expected: all letbe test results report 0 errors and 0 failures.
