# Required Precomputed Color Diversity Design

Date: 2026-07-09

## Purpose

Add a required-task strategy mode that uses an offline precomputed placement
plan for the fixed required task: 35 detected tetrominoes, 7 colors, 5 pieces
per color, with the existing runtime still executing 34 placements.

The precomputed plan is optimized for the competition scoring rule: maximize
the number of final board rows whose distinct color count is at least 4.
Runtime path translation and yaw weights remain separate and unchanged.

## Existing System Summary

The current required task uses `LegacyStrategySolver::Solve()`:

- It loads piece definitions from `letbe/data/t.txt`.
- It receives color counts from the vision result.
- It performs row-major DFS and returns the first 34-step plan that reaches
  the legacy last-row termination condition.
- It validates the final sequence with `ValidateSupportSequence()`.
- `VisionPipeline::BuildCommands()` then applies target assignment and
  `path_optimization` to pick physical same-color blocks efficiently.

The current advanced task already has a separate `advanced_strategy` mode and
can search support-valid plans, but that logic is not used for required tasks
and its objective is row fullness, not color diversity.

## Requirements

- Add an operator-facing required strategy mode in config.
- Keep the old required behavior available.
- Add a precomputed required plan file for the fixed 7x5 required task.
- Runtime mode must not perform expensive search.
- Runtime must verify the precomputed plan before using it.
- The selected plan must still produce normal `PlacementStep` values,
  including stable placement reference fields.
- Support legality stays identical to `ValidateSupportSequence()`:
  first layer is allowed; every later piece must have at least one occupied
  cell directly below one of its cells at placement time.
- The color-diversity score is the count of final rows where the number of
  distinct occupied colors is `>= required_strategy/min_colors_per_row`,
  default `4`.
- Translation and rotation path weights must not affect the selected board
  layout.

## Chosen Approach

Add a new config block:

```yaml
required_strategy:
  mode: "precomputed_color_diversity"
  precomputed_plan_path: ""
  min_colors_per_row: 4
  verify_precomputed_plan: true
  fallback_to_support_first: true
```

`mode` values:

- `support_first`: current required DFS behavior.
- `precomputed_color_diversity`: load and execute the offline plan.

The default config will use `precomputed_color_diversity` because the user
confirmed required tasks are fixed at 7 colors x 5 pieces. Setting
`support_first` restores the previous behavior.

If `precomputed_plan_path` is empty, launch files or runtime path resolution can
continue to use the package default path:

```text
letbe/data/required_color_diversity_optimal_plan.txt
```

## Plan File Format

Use a simple whitespace text format so no YAML parser dependency is added:

```text
# step color way anchor_x anchor_y
1 PURPLE 0 0 0
2 YELLOW 2 0 3
...
```

The runtime parser ignores blank lines and lines beginning with `#`.

Each data line contains:

- 1-based step number.
- color string accepted by `PieceColorToIndex()`.
- orientation index from `t.txt`.
- anchor x.
- anchor y.

## Runtime Data Flow

Required task:

```text
vision counts
  -> required_strategy/mode
  -> support_first: existing Solve() DFS
  -> precomputed_color_diversity:
       load plan file
       verify fixed 7x5 availability and 34 steps
       build PlacementStep values from the plan
       ValidateSupportSequence()
  -> BuildCommands()
  -> path_optimization assignment_only/legacy
```

The precomputed mode checks the actual detected counts before using the plan.
If the scene is not the fixed 5-per-color required task, the mode either falls
back or fails according to `fallback_to_support_first`.

## Offline Optimal Search

The offline search is used to generate the plan file, not during normal runs.

It must:

- Parse the same `t.txt` template.
- Use fixed counts `[5, 5, 5, 5, 5, 5, 5]`.
- Generate support-valid 34-step sequences.
- Score final boards by rows with at least 4 distinct colors.
- Exhaust the search or otherwise prove no better plan remains before accepting
  the generated plan as optimal.
- Print the final row color counts and best score.

This can be implemented as a test/development utility first. The checked-in
runtime only trusts the emitted plan after re-validating it.

## Testing

Focused tests will cover:

- Runtime config loads `required_strategy` fields.
- `support_first` mode still returns the existing 34-step required plan.
- `precomputed_color_diversity` mode loads the plan and returns 34 steps.
- The loaded plan validates with `ValidateSupportSequence()`.
- The loaded plan uses no more than five pieces of any color.
- The final board score has at least as many qualifying rows as the old plan.
- Bad plan files fail validation or trigger fallback according to config.
- Existing stable placement reference behavior for BROWN/GREEN/BLUE remains
  intact because `PlacementStep` generation uses the same reference logic.

## Rollback

To restore the previous required strategy:

```yaml
required_strategy:
  mode: "support_first"
```

Path optimization, yaw continuity, and stable reference point settings do not
need to change.
