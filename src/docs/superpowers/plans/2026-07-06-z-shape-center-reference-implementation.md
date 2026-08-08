# Z Shape Center Reference Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make GREEN and BLUE Z/S pieces use the whole-piece center as their stable grasp and placement reference, defaulting the new switches to enabled while preserving legacy fallback.

**Architecture:** Extend the existing `strategy.reference_point_mode` stable-reference system instead of adding a separate Z-only path. Keep detection, strategy, command generation, visual annotation, reports, config summaries, docs, and tests consistent.

**Tech Stack:** ROS1 Noetic, C++17, OpenCV, catkin, gtest, YAML loaded through rosparam.

---

## File Structure

- Modify `letbe/include/letbe/runtime_config.h`: add GREEN/BLUE stable config fields.
- Modify `letbe/src/runtime_config.cpp`: load, summarize, and default the new fields.
- Modify `letbe/config/app.yaml`: add default-enabled GREEN/BLUE switches and update comments.
- Modify `letbe/src/target.cpp`: select canonical `(150,100)` for GREEN/BLUE stable grasp and improve annotated reference markers.
- Modify `letbe/src/strategy.cpp`: select four-cell average center for GREEN/BLUE stable placement in required and advanced solvers.
- Modify `letbe/src/vision_pipeline.cpp`: include GREEN/BLUE in stable-reference awareness so yaw equivalence and command metadata stay consistent.
- Modify `letbe/src/vision_report_capture_node.cpp`: include GREEN/BLUE switches in report snapshots and show legacy/stable values in summaries.
- Modify `letbe/bd/STABLE_REFERENCE_POINTS.md`: document the new Z/S center rule and rollback switches.
- Modify `letbe/CMakeLists.txt`: add a focused gtest target.
- Create `letbe/test/test_z_shape_reference_points.cpp`: cover GREEN/BLUE target and placement behavior.

## Task 1: Add Failing Tests

**Files:**
- Create: `letbe/test/test_z_shape_reference_points.cpp`
- Modify: `letbe/CMakeLists.txt`

- [x] **Step 1: Write target detector tests**

Create tests that synthesize GREEN status code `30` and BLUE status code `51`
as 300x200 binary masks. With `reference_point_mode = kStable` and the new
switches enabled, assert the selected point projected back to canonical code
space is `(150.0, 100.0)`.

- [x] **Step 2: Write strategy placement tests**

Load `letbe/data/t.txt`, solve required and advanced placements, and assert
GREEN/BLUE stable placements use `center_board_x/y`.

- [x] **Step 3: Run red verification**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe run_tests_letbe_gtest_test_z_shape_reference_points
```

Expected before implementation: compile failure because
`StrategyConfig::stable_green_enabled` and `stable_blue_enabled` do not exist.

## Task 2: Implement Config and Runtime Summary

**Files:**
- Modify: `letbe/include/letbe/runtime_config.h`
- Modify: `letbe/src/runtime_config.cpp`
- Modify: `letbe/config/app.yaml`
- Modify: `letbe/src/vision_report_capture_node.cpp`

- [x] **Step 1: Add config fields**

Add:

```cpp
bool stable_green_enabled = true;
bool stable_blue_enabled = true;
```

to `StrategyConfig`.

- [x] **Step 2: Load rosparams**

Read:

```text
strategy/stable_green_enabled
strategy/stable_blue_enabled
```

near the existing stable color params.

- [x] **Step 3: Update config surfaces**

Add both switches to `config/app.yaml`, `DescribeConfig()`, and vision report
config snapshot output.

- [x] **Step 4: Run tests**

Run the focused gtest command again. Expected result: tests still fail because
target and strategy logic are not implemented yet.

## Task 3: Implement GREEN/BLUE Center References

**Files:**
- Modify: `letbe/src/target.cpp`
- Modify: `letbe/src/strategy.cpp`
- Modify: `letbe/src/vision_pipeline.cpp`

- [x] **Step 1: Update stable-reference switches**

Include GREEN and BLUE in every local `StableReferenceEnabledForColor()` switch.

- [x] **Step 2: Add stable canonical pick point**

In `StableCanonicalPickPoint()`, return:

```cpp
cv::Point2d(150.0, 100.0)
```

for GREEN and BLUE.

- [x] **Step 3: Add stable place center**

In both required and advanced `choose_reference()` lambdas, use
`average_reference(orientation)` for GREEN and BLUE.

- [x] **Step 4: Run focused tests**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe run_tests_letbe_gtest_test_z_shape_reference_points
```

Expected: test target builds and passes.

## Task 4: Improve Visual Display and Docs

**Files:**
- Modify: `letbe/src/target.cpp`
- Modify: `letbe/src/vision_report_capture_node.cpp`
- Modify: `letbe/bd/STABLE_REFERENCE_POINTS.md`

- [x] **Step 1: Draw comparison reference markers**

Runtime annotated images should keep the selected reference marker prominent
and draw the non-selected legacy/stable comparison marker smaller when available
and different from the selected point.

- [x] **Step 2: Update report text**

The markdown target summary should show selected, legacy, and stable pick
coordinates so the center can be audited from saved reports.

- [x] **Step 3: Update stable reference documentation**

Document GREEN/BLUE as Z/S pieces using whole-piece center in stable mode and
show the per-color rollback switches.

## Task 5: Full Verification

**Files:**
- All modified files.

- [x] **Step 1: Run focused regression test**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe run_tests_letbe_gtest_test_z_shape_reference_points
```

Expected: exit 0.

- [x] **Step 2: Build package**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
```

Expected: exit 0.

- [x] **Step 3: Run available package tests**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe run_tests
```

Expected: exit 0 or clearly report any unrelated environment limitation.
