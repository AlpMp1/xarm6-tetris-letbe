# Required Precomputed Color Diversity Implementation Plan

**Goal:** Add a required-task precomputed strategy mode that executes a
validated offline color-diversity plan for the fixed 7x5 required task.

**Architecture:** Extend `StrategyConfig` with a `required_strategy` surface,
keep old support-first required DFS, add a plan-file parser/validator path in
`LegacyStrategySolver::Solve()`, and store the generated fixed plan under
`letbe/data`.

**Tech Stack:** ROS1 Noetic, C++17, catkin, gtest, simple text plan format.

## File Structure

- Modify `letbe/include/letbe/runtime_config.h`
- Modify `letbe/src/runtime_config.cpp`
- Modify `letbe/config/app.yaml`
- Modify `letbe/include/letbe/strategy.h`
- Modify `letbe/src/strategy.cpp`
- Modify `letbe/src/vision_report_capture_node.cpp`
- Modify `letbe/src/calibration_ui_node.cpp`
- Modify `letbe/src/runtime_config_writer.cpp`
- Modify `letbe/CMakeLists.txt`
- Add `letbe/data/required_color_diversity_optimal_plan.txt`
- Add `letbe/test/test_required_precomputed_strategy.cpp`
- Add docs under `letbe/bd` if the final behavior needs operator notes.

## Task 1: Add Failing Tests

- [x] Add a focused gtest for required strategy config defaults and explicit
      `precomputed_color_diversity` loading.
- [x] Add a focused gtest that solves fixed 7x5 counts in `support_first` mode.
- [x] Add a focused gtest that solves fixed 7x5 counts in
      `precomputed_color_diversity` mode from the default data file.
- [x] Assert the returned plan has 34 steps, validates support, and uses no
      more than five pieces per color.
- [x] Add helpers to compute final row distinct-color counts and the number of
      rows whose count is at least `min_colors_per_row`.
- [x] Assert the precomputed plan score is at least the support-first score.
- [x] Add a bad-plan-file test that verifies fallback or failure behavior.
- [x] Run the new focused test and observe failure before implementation.

## Task 2: Runtime Config Surface

- [x] Add required-strategy fields to `StrategyConfig`:
      `required_mode`, `required_precomputed_plan_path`,
      `required_min_colors_per_row`, `required_verify_precomputed_plan`,
      `required_fallback_to_support_first`.
- [x] Load `required_strategy/*` params in `LoadConfig()`.
- [x] Normalize/validate `required_strategy/mode` as
      `support_first` or `precomputed_color_diversity`.
- [x] Add fields to `DescribeConfig()`.
- [x] Add fields to `vision_report_capture_node` config snapshots.
- [x] Add editable fields to runtime config writer and calibration UI.
- [x] Update `app.yaml` comments and defaults.

## Task 3: Plan Parser and Placement Builder

- [x] Add a small plan-line parser in `strategy.cpp` for:
      `step color way anchor_x anchor_y`.
- [x] Add helper logic to build `PlacementStep` from color, orientation, and
      anchor using the same reference selection logic as current required and
      advanced solvers.
- [x] Share or duplicate only small local helpers where needed to keep the
      change scoped.
- [x] Verify plan lines are 1-based contiguous and exactly
      `expected_commands` entries.
- [x] Verify color counts do not exceed detected counts.
- [x] Verify the fixed 7x5 precondition for precomputed mode, with fallback
      handling if enabled.
- [x] Run `ValidateSupportSequence()` after parsing.

## Task 4: Generate and Store the Plan

- [x] Build an offline search/generation path or temporary developer utility
      that exhaustively searches fixed 7x5 support-valid 34-step plans.
- [x] Score final boards by rows with at least four distinct colors.
- [x] Record row distinct-color counts for the best plan.
- [x] Save the selected plan to
      `letbe/data/required_color_diversity_optimal_plan.txt`.
- [x] Keep the runtime independent from the search cost.

## Task 5: Verification

- [x] Run focused test:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_required_precomputed_strategy
```

- [x] Run existing focused reference test:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_z_shape_reference_points
```

- [x] Build package:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
```

- [x] Run full package tests:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe
catkin_test_results build/test_results/letbe
```

- [x] Scan docs and new plan files for incomplete markers.
