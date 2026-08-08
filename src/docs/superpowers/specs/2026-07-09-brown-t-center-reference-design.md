# Brown T Center Reference Design

Date: 2026-07-09

## Purpose

Change the BROWN T piece so its stable grasp and placement reference point is
the center of the whole piece bounding rectangle, while preserving a
configuration switch back to the original legacy BROWN reference points.

This continues the existing stable reference work in `letbe` and keeps BROWN
consistent with the previously changed GREEN/BLUE center-reference behavior.

## Existing System Summary

The current `letbe` stable reference system already supports per-color switches
for ORANGE, RED, YELLOW, PURPLE, GREEN, and BLUE:

- `strategy.reference_point_mode` selects `legacy` or `stable`.
- `TargetDetector::ComputePickPoint()` computes both legacy and stable image
  pick points and selects one final `target.pick_point`.
- `LegacyStrategySolver` computes both legacy board reference and
  `center_board_x/y` for every placement.
- `VisionPipeline::BuildCommandForPair()` maps the selected image pick point
  and selected board reference into robot coordinates.
- Runtime annotated images and vision reports expose both legacy and stable
  pick points for debugging.

Before this change, BROWN was the final coded piece that remained legacy-only:

- Its final grasp point comes from `legacy_pick_points.brown_updown_true` or
  `legacy_pick_points.brown_updown_false`.
- Its final placement point comes from the template suction anchor.
- `brown_equivalence_deg` is `0.0`, which is correct because T pieces are not
  180 degree equivalent.

## Requirements

- Add `strategy.stable_brown_enabled`, defaulting to `true`.
- In `reference_point_mode: "stable"` with the BROWN switch enabled, BROWN uses
  the normalized coded-piece rectangle center `(150.0, 100.0)` as the grasp
  reference.
- BROWN stable placement uses the final T-piece four-cell average center
  already stored as `center_board_x/y`.
- If `reference_point_mode: "legacy"` or `stable_brown_enabled: false`, BROWN
  returns to the existing `legacy_pick_points.brown_updown_true/false` grasp
  points and legacy template placement anchor.
- `brown_equivalence_deg` remains `0.0`; this change must not treat T pieces as
  Z/S pieces.
- Required and advanced strategy paths must behave the same way.
- Visual annotation, saved reports, config summaries, and stable-reference docs
  must include BROWN.
- Tests must verify center grasp, legacy fallback, required placement center,
  advanced placement center, and unchanged BROWN yaw equivalence config.

## Chosen Approach

Extend the existing stable reference system:

```yaml
strategy:
  stable_brown_enabled: true
```

Implementation details:

- Add `stable_brown_enabled` to `StrategyConfig`.
- Load `strategy/stable_brown_enabled` in `LoadConfig()`.
- Include BROWN in each local `StableReferenceEnabledForColor()` helper in
  `target.cpp`, `strategy.cpp`, and `vision_pipeline.cpp`.
- Return `cv::Point2d(150.0, 100.0)` for BROWN in
  `StableCanonicalPickPoint()`.
- Use `average_reference(orientation)` for BROWN in both required and advanced
  strategy `choose_reference()` paths.
- Keep `brown_equivalence_deg: 0.0` and update comments to make that deliberate.

This keeps all color reference behavior inside one operator-facing model:
`reference_point_mode: "stable"` plus per-color switches.

## Data Flow

Vision grasp path:

```text
BROWN target -> legacy point and stable center point
             -> selected target.pick_point
             -> pick_transform
             -> robot pick XY
```

Placement path:

```text
BROWN T template orientation
  -> legacy suction anchor and four-cell average center
  -> selected placement.board_x/y
  -> place_transform
  -> robot place XY
```

Yaw path:

```text
brown_equivalence_deg = 0.0
  -> no 180-degree T equivalence
  -> final T orientation remains orientation-sensitive
```

## Testing

Extend the existing focused reference-point gtest:

- Detect BROWN status codes `58` and `23` with stable BROWN enabled and assert
  the selected pick point projects back to `(150.0, 100.0)`.
- Disable `stable_brown_enabled` and assert BROWN falls back to legacy
  `brown_updown_*` behavior.
- Solve required strategy and assert every BROWN placement with stable enabled
  has `stable_place_reference_selected == true` and
  `board_x/y == center_board_x/y`.
- Solve advanced strategy with BROWN and assert the same placement center
  behavior.
- Assert the default `YawContinuityConfig::brown_equivalence_deg` remains `0.0`.

Verification commands:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_z_shape_reference_points
catkin_make --pkg letbe
catkin_make run_tests_letbe
catkin_test_results build/test_results/letbe
```

## Rollback

To keep other stable references while returning only BROWN to old behavior:

```yaml
strategy:
  stable_brown_enabled: false
```

To return all colors to old behavior:

```yaml
strategy:
  reference_point_mode: "legacy"
```
