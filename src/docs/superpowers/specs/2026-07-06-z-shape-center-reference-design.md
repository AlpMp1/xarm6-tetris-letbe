# Z Shape Center Reference Design

Date: 2026-07-06

## Purpose

Change the GREEN and BLUE Z/S pieces so their stable grasp and placement
reference point is the center of the whole piece bounding rectangle, while
preserving a configuration switch back to the original legacy reference points.

This change applies to `letbe`, the main ROS package under
`/home/lhy/xarm_ws/src/letbe`.

## Existing System Summary

`letbe` already has a stable reference point mode:

- `strategy.reference_point_mode` selects `legacy` or `stable`.
- `strategy.stable_orange_enabled`, `stable_red_enabled`,
  `stable_yellow_enabled`, and `stable_purple_enabled` control stable behavior
  per color.
- `TargetDetector::ComputePickPoint()` stores both `legacy_pick_point` and
  `stable_pick_point`, then selects `pick_point`.
- `LegacyStrategySolver` stores both legacy board reference and four-cell
  center board reference in `PlacementStep`.
- `VisionPipeline::BuildCommandForPair()` maps `pick_point` with
  `pick_transform` and maps `placement.board_x/y` with `place_transform`.
- Annotated images already label targets with `:S` or `:L`, but they only draw
  the final selected pick point today.

The current implementation explicitly excludes GREEN and BLUE from stable
reference selection, even though `yaw_continuity` already treats them as Z/S
pieces with 180 degree equivalence.

## Requirements

- Add config switches for GREEN and BLUE stable references.
- Default both switches to `true` in `config/app.yaml` and in
  `StrategyConfig` defaults.
- In `reference_point_mode: "stable"`, GREEN and BLUE use a grasp point at the
  center of the normalized 300x200 code rectangle: `(150.0, 100.0)`.
- If `reference_point_mode: "legacy"` or the per-color switch is `false`,
  GREEN and BLUE keep their current legacy points from
  `strategy.legacy_pick_points`.
- Placement must use the matching four-cell average center for GREEN and BLUE
  when their stable switch is active.
- Required and advanced strategy flows must behave the same way.
- Visual output must show the selected center point clearly and keep enough
  legacy/stable reference information for A/B debugging.
- Logs, config summaries, and vision reports must include the new switches.
- Tests must verify both visual target reference selection and strategy place
  reference selection.

## Chosen Approach

Extend the existing stable reference system instead of adding a separate Z-only
mode.

New fields:

```yaml
strategy:
  stable_green_enabled: true
  stable_blue_enabled: true
```
In C++:

- Add `stable_green_enabled` and `stable_blue_enabled` to `StrategyConfig`.
- Update all local stable-reference switches in `target.cpp`, `strategy.cpp`,
  and `vision_pipeline.cpp`.
- Make `StableCanonicalPickPoint()` return `(150.0, 100.0)` for GREEN and BLUE.
- Make strategy `choose_reference()` use `average_reference()` for GREEN and
  BLUE when stable is enabled.
- Update annotated drawing so the selected point remains prominent and the
  non-selected reference point is still visible for comparison.

This matches existing ORANGE and RED center-reference behavior and keeps
operator-facing behavior in one conceptual model.

## Data Flow

Vision path:

```text
binary mask -> TargetDetector -> legacy/stable image pick points
            -> selected target.pick_point -> pick_transform -> robot pick XY
```

Strategy path:

```text
t.txt orientation -> legacy suck cell and average four-cell center
                  -> selected placement.board_x/y -> place_transform
                  -> robot place XY
```

Yaw equivalence path:

```text
placement.board_x/y and center_board_x/y
  -> AdjustPlaceReferenceForYawEquivalence()
  -> unchanged when selected reference already equals center
```

## Visual Behavior

Annotated runtime images should draw:

- selected pick point as a larger red marker when stable is selected;
- selected legacy pick point as a white marker when legacy is selected;
- available comparison reference as a smaller marker when it differs from the
  selected point.

For GREEN and BLUE stable mode, the red point must appear at the visual center
of the whole detected Z/S bounding rectangle, not on the old upper small-cell
anchor.

Vision report CSV already exports `legacy_pick_u/v`, `stable_pick_u/v`,
`stable_available`, and `stable_selected`. The config snapshot and markdown
summary should include the new switches.

## Testing

Add a focused gtest file:

- Build synthetic GREEN and BLUE 2x3 masks from status codes `30` and `51`.
- Detect each target with stable mode enabled and assert:
  - `stable_pick_point_available == true`;
  - `stable_pick_point_selected == true`;
  - the selected point projected back to normalized code space is
    `(150.0, 100.0)` within tolerance.
- Detect GREEN with `stable_green_enabled == false` and assert it falls back to
  legacy.
- Solve the existing required strategy with GREEN/BLUE stable enabled and assert
  every GREEN/BLUE placement has `stable_place_reference_selected == true` and
  `board_x/y == center_board_x/y`.
- Solve advanced strategy with a GREEN/BLUE order and assert the same placement
  center behavior.

Verification commands:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe run_tests_letbe_gtest_test_z_shape_reference_points
catkin_make --pkg letbe
```

## Rollback

Operators can return to old behavior by either:

```yaml
strategy:
  reference_point_mode: "legacy"
```

or by keeping stable mode for other colors while disabling only Z/S:

```yaml
strategy:
  stable_green_enabled: false
  stable_blue_enabled: false
```
