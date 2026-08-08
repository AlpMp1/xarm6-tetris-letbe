# Required Color Diversity Plan

This project now supports a required-task strategy mode that skips runtime
search and uses a precomputed fixed plan.

## Config

```yaml
required_strategy:
  mode: "precomputed_color_diversity"
  min_colors_per_row: 4
  verify_precomputed_plan: true
  fallback_to_support_first: true
```

Rollback to the old required strategy:

```yaml
required_strategy:
  mode: "support_first"
```

## Fixed Assumption

The precomputed plan is only for the required task shape:

- 35 detected pieces.
- 7 managed colors.
- 5 pieces per color.
- 34 executed placements, preserving the existing required-task semantics.

If the detected color counts are not exactly five per color, the precomputed
mode is rejected and can fall back to `support_first`.

## Score

The optimization target is:

```text
number of final board rows where distinct occupied colors >= 4
```

The checked-in plan reaches `14/14` rows:

```text
6 6 6 6 7 6 6 5 6 6 5 5 4 4
```

Because the board has 14 rows total, `14/14` is the theoretical maximum for
this scoring rule.

## Runtime Behavior

Runtime does not search. It loads:

```text
letbe/data/required_color_diversity_optimal_plan.txt
```

The plan is verified before use when `verify_precomputed_plan` is true:

- contiguous 34 steps
- valid color and orientation
- no more than five pieces of any color
- in-bounds placement
- no overlap
- support rule is satisfied at every step

Path optimization remains separate. Translation and yaw weights still only
affect same-color physical block selection and do not change this final board
layout.
