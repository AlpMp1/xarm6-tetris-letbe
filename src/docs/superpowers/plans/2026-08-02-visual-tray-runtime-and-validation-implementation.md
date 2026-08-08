# Visual Tray Runtime and Placement Verification Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a strict optional visual-tray placement source to required, advanced, and vision-check runs, plus a safe two-step visual tray verification tool in the placement calibration UI.

**Architecture:** Reuse `tray_grid_mvp` for one-frame 10×14 detection and store the fitted grid-to-pixel homography in `TrayGridResult`. Runtime placement resolves `(board_x, board_y)` through `(grid_x, grid_y) = (board_y, board_x)`, then through the existing `pick_transform`; calibration verification reuses the same mapping and existing prepared xArm move functions. The old `place_transform` remains available only when `execution.use_visual_tray` is false.

**Tech Stack:** C++17, ROS1 Noetic, OpenCV, xArm ROS services, catkin, GoogleTest, plain HTML/CSS/JavaScript.

## Global Constraints

- Preserve the existing 14×10 strategy, precomputed plans, reference points, piece detection, HSV refinement, code thresholds, compensation, yaw, path optimization, and Z models.
- `board_x` remains 0–13 and maps to `grid_y`; `board_y` remains 0–9 and maps to `grid_x`.
- Visual tray mode requires 140 measured points and maximum grid residual no greater than 2 px; never fill missing points.
- When `execution.use_visual_tray=true`, never read, call, or fall back to `calibration.place_transform` for placement XY.
- Use the same rectified frame for piece and tray detection in each runtime attempt; do not cache a prior runtime tray result.
- Verification capture must move to the configured 485 mm standby pose and wait for a newer frame before detection.
- Verification descent requires a successful safe-height move for the same capture generation and selected coordinate.
- Verification clearance defaults to 10 mm and must be finite and greater than 0; `safeZ` must be above the descent target.
- Do not enable suction in verification and do not add automatic tray contact.
- Do not save verification frame batches, masks, or videos; keep only the latest in-memory state and debug image.
- Keep the implementation minimal: no new ROS node, no new service message, no database, no detector tuning UI, and no strategy changes.
- `/home/lhy/xarm_ws` is not a Git repository, so commit steps are intentionally omitted; preserve all unrelated user files and edits.

---

## File Structure

**Modify:**

- `src/letbe/include/letbe/tray_grid_mvp.h` — expose the fitted homography and one shared grid-to-pixel mapping function.
- `src/letbe/src/tray_grid_mvp.cpp` — retain the homography from detection, validate mapping inputs, and support a selected-point preview.
- `src/letbe/test/test_tray_grid_mvp.cpp` — cover integer/fractional mapping, invalid results, bounds, and selected-dot rendering.
- `src/letbe/CMakeLists.txt` — move `tray_grid_mvp.cpp` into `letbe_core` and register one runtime-placement test.
- `src/letbe/include/letbe/runtime_config.h` — add `ExecutionConfig::use_visual_tray`.
- `src/letbe/src/runtime_config.cpp` — load and describe `execution/use_visual_tray`.
- `src/letbe/src/runtime_config_writer.cpp` — allow the new Boolean path.
- `src/letbe/config/app.yaml` — add the documented default `use_visual_tray: false`.
- `src/letbe/test/test_top_face_config.cpp` — assert the default is backward compatible.
- `src/letbe/test/test_runtime_config_writer.cpp` — verify the Boolean is written without disturbing surrounding YAML.
- `src/letbe/include/letbe/vision_pipeline.h` — declare the shared placement resolver and pass a tray result into command construction.
- `src/letbe/include/letbe/types.h` — add compact tray-detection diagnostics to `VisionResult`.
- `src/letbe/src/vision_pipeline.cpp` — detect/annotate the tray, block on failure, and resolve all runtime placement paths through the selected source.
- `src/letbe/src/planner_node.cpp` — publish the existing annotated result and log tray status/source.
- `src/letbe/src/calibration_ui_node.cpp` — subscribe to runtime debug images; implement fresh-frame capture and four visual verification endpoints using in-memory generation state.
- `src/letbe/web/calibration_ui/run.html` — add the shared placement-source checkbox card.
- `src/letbe/web/calibration_ui/run.js` — load/save/lock the checkbox and display its current source.
- `src/letbe/web/calibration_ui/index.html` — split the place tab into legacy and visual-verification cards.
- `src/letbe/web/calibration_ui/app.js` — implement capture/select/safe/descend UI state transitions.
- `src/letbe/web/calibration_ui/styles.css` — add compact responsive layouts for both pages.

**Create:**

- `src/letbe/test/test_visual_tray_placement.cpp` — isolate and prove static-versus-visual placement source selection, axis adaptation, fractional coordinates, and strict failure.

No other production file or executable is required.

---

### Task 1: Make the existing tray result reusable as a coordinate mapping

**Files:**

- Modify: `src/letbe/include/letbe/tray_grid_mvp.h`
- Modify: `src/letbe/src/tray_grid_mvp.cpp`
- Modify: `src/letbe/test/test_tray_grid_mvp.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**

- Produces: `TrayGridResult::grid_to_pixel`, a valid `cv::Matx33d` only when `result.ok` is true.
- Produces: `bool MapTrayGridPoint(const TrayGridResult&, double grid_x, double grid_y, cv::Point2d* pixel, std::string* error)`.
- Produces: `DrawTrayGridResult(..., int selected_grid_x = -1, int selected_grid_y = -1)`; existing two-argument calls remain source compatible.

- [ ] **Step 1: Write failing mapping and rendering tests**

Extend `test_tray_grid_mvp.cpp` with tests equivalent to:

```cpp
using letbe::calibration::MapTrayGridPoint;

TEST(TrayGridMvpTest, MapsIntegerAndFractionalGridCoordinates) {
  const TrayGridResult result = DetectTrayGrid(MakeGridImage());
  ASSERT_TRUE(result.ok) << result.status;

  cv::Point2d integer_pixel;
  std::string error;
  ASSERT_TRUE(MapTrayGridPoint(result, 0.0, 0.0,
                               &integer_pixel, &error)) << error;
  EXPECT_NEAR(integer_pixel.x, FindPoint(result, 0, 0).center.x, 1.0);
  EXPECT_NEAR(integer_pixel.y, FindPoint(result, 0, 0).center.y, 1.0);

  cv::Point2d half_pixel;
  ASSERT_TRUE(MapTrayGridPoint(result, 4.5, 6.5,
                               &half_pixel, &error)) << error;
  const cv::Point2d expected =
      0.25 * (FindPoint(result, 4, 6).center +
              FindPoint(result, 5, 6).center +
              FindPoint(result, 4, 7).center +
              FindPoint(result, 5, 7).center);
  EXPECT_NEAR(half_pixel.x, expected.x, 1.0);
  EXPECT_NEAR(half_pixel.y, expected.y, 1.0);
}

TEST(TrayGridMvpTest, RejectsFailedNonFiniteAndOutOfRangeMapping) {
  TrayGridResult failed;
  cv::Point2d pixel;
  std::string error;
  EXPECT_FALSE(MapTrayGridPoint(failed, 0.0, 0.0, &pixel, &error));

  const TrayGridResult valid = DetectTrayGrid(MakeGridImage());
  ASSERT_TRUE(valid.ok);
  EXPECT_FALSE(MapTrayGridPoint(valid, -0.01, 0.0, &pixel, &error));
  EXPECT_FALSE(MapTrayGridPoint(valid, 9.01, 0.0, &pixel, &error));
  EXPECT_FALSE(MapTrayGridPoint(valid, 0.0, 13.01, &pixel, &error));
  EXPECT_FALSE(MapTrayGridPoint(
      valid, std::numeric_limits<double>::quiet_NaN(), 0.0,
      &pixel, &error));
}

TEST(TrayGridMvpTest, DrawsSelectedPointAsSmallDot) {
  const cv::Mat image = MakeGridImage();
  const TrayGridResult result = DetectTrayGrid(image);
  ASSERT_TRUE(result.ok);
  const cv::Mat annotated = DrawTrayGridResult(image, result, 3, 4);
  const cv::Point center(
      cvRound(FindPoint(result, 3, 4).center.x),
      cvRound(FindPoint(result, 3, 4).center.y));
  EXPECT_EQ(annotated.at<cv::Vec3b>(center + cv::Point(1, 0)),
            cv::Vec3b(0, 0, 255));
  EXPECT_EQ(annotated.at<cv::Vec3b>(center + cv::Point(3, 0)),
            image.at<cv::Vec3b>(center + cv::Point(3, 0)));
}
```

Add `<limits>` to the test includes.

- [ ] **Step 2: Build the focused test and confirm it fails for missing API**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe tests
./devel/lib/letbe/test_tray_grid_mvp
```

Expected: compilation fails because `grid_to_pixel`, `MapTrayGridPoint`, and the selected-point overload do not exist yet.

- [ ] **Step 3: Retain and expose the existing fitted homography**

First, in `CMakeLists.txt`, add `src/tray_grid_mvp.cpp` to `letbe_core` and
remove it from `letbe_calibration`. Do not create a new library. This allows
`vision_pipeline.cpp` to call the detector without a
`letbe_core -> letbe_calibration -> letbe_core` cycle.

Add this field to `TrayGridResult`:

```cpp
cv::Matx33d grid_to_pixel = cv::Matx33d::eye();
```

After the existing `cv::findHomography` succeeds and passes residual validation, copy its nine `double` elements into `result.grid_to_pixel`. Do not refit from four corners and do not mark a failed result valid.

Implement `MapTrayGridPoint` to:

1. reject null output, `!result.ok`, non-finite inputs, and coordinates farther
   than `1e-6` outside `[0, columns-1] × [0, rows-1]`;
2. clamp only that `1e-6` floating-point tolerance to the exact boundary, then
   multiply `[grid_x, grid_y, 1]` by `grid_to_pixel`;
3. reject non-finite output or a denominator with absolute value below `1e-12`;
4. return the divided pixel coordinate.

Change `DrawTrayGridResult` to keep every ordinary center as the existing one-pixel red mark and, only when both selected indices are valid, draw the selected center as `cv::circle(..., radius=2, thickness=cv::FILLED, lineType=cv::LINE_AA)`.

- [ ] **Step 4: Run the detector tests**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe tests
./devel/lib/letbe/test_tray_grid_mvp
```

Expected: all synthetic tests and `DetectsCompleteCurrentTrayImage` pass; the saved real image remains 140/140 with maximum residual at most 1 px under the current tighter assertion.

---

### Task 2: Add the backward-compatible runtime configuration switch

**Files:**

- Modify: `src/letbe/include/letbe/runtime_config.h`
- Modify: `src/letbe/src/runtime_config.cpp`
- Modify: `src/letbe/src/runtime_config_writer.cpp`
- Modify: `src/letbe/config/app.yaml`
- Modify: `src/letbe/test/test_top_face_config.cpp`
- Modify: `src/letbe/test/test_runtime_config_writer.cpp`

**Interfaces:**

- Produces: `ExecutionConfig::use_visual_tray`, default `false`.
- Produces: editable runtime path `execution/use_visual_tray` of type `ValueType::kBool`.
- Consumed later by: `VisionPipeline`, run config JSON, and `run.js`.

- [ ] **Step 1: Write failing default and YAML writer tests**

Add to the default-config test:

```cpp
TEST(RuntimeConfigTest, VisualTrayIsOptInByDefault) {
  const letbe::AppConfig config;
  EXPECT_FALSE(config.execution.use_visual_tray);
}
```

Add a writer test using the existing `TestRoot`, `WriteText`, `Slurp`, and
`BoolValue` helpers:

```cpp
TEST(RuntimeConfigWriterTest, UpdatesVisualTrayBoolean) {
  const fs::path config = TestRoot("visual_tray") / "app.yaml";
  WriteText(config,
            "execution:\n"
            "  use_visual_tray: false  # keep comment\n"
            "  dry_run: true\n");
  ConfigWriteResult result;
  std::string error;
  ASSERT_TRUE(WriteRuntimeConfig(
      config,
      {ConfigPatch{"execution/use_visual_tray", BoolValue(true)}},
      "unit", &result, &error)) << error;
  const std::string text = Slurp(config);
  EXPECT_NE(text.find("use_visual_tray: true  # keep comment"),
            std::string::npos);
}
```

- [ ] **Step 2: Run the focused tests and confirm failure**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe tests
./devel/lib/letbe/test_top_face_config
./devel/lib/letbe/test_runtime_config_writer
```

Expected: compilation or writer-path failure because the field and allowed path do not exist.

- [ ] **Step 3: Implement the minimum config chain**

Add to `ExecutionConfig`:

```cpp
bool use_visual_tray = false;
```

In `LoadConfig`, read:

```cpp
private_nh.param("execution/use_visual_tray",
                 config->execution.use_visual_tray,
                 config->execution.use_visual_tray);
```

Add `placement_source=visual_tray|static_place_transform` to `DescribeConfig` so the planner startup log identifies the source.

Add `{"execution/use_visual_tray", ValueType::kBool}` to the runtime writer allowlist.

Under the existing `execution:` section of `app.yaml`, add:

```yaml
  # true：每次从当前矫正图识别完整托盘点阵并计算放置 XY；失败时禁止运行。
  # false：继续使用 calibration/place_transform 的静态放置标定。
  use_visual_tray: false
```

Do not add tray threshold fields to YAML in this change.

- [ ] **Step 4: Run the config tests**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe tests
./devel/lib/letbe/test_top_face_config
./devel/lib/letbe/test_runtime_config_writer
```

Expected: both binaries pass, and old YAML without the new key still loads with `false`.

---

### Task 3: Route every runtime placement through one strict resolver

**Files:**

- Create: `src/letbe/test/test_visual_tray_placement.cpp`
- Modify: `src/letbe/include/letbe/vision_pipeline.h`
- Modify: `src/letbe/include/letbe/types.h`
- Modify: `src/letbe/src/vision_pipeline.cpp`
- Modify: `src/letbe/src/planner_node.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**

- Consumes: `ExecutionConfig::use_visual_tray`, `TrayGridResult`, and `MapTrayGridPoint`.
- Produces:

```cpp
bool ResolvePlaceRobotPoint(
    const AppConfig& config,
    const calibration::TrayGridResult* tray,
    const cv::Point2d& place_board,
    cv::Point2d* place_mm,
    cv::Point2d* tray_pixel,
    std::string* error);
```

- Produces compact `VisionResult` fields: `tray_vision_enabled`, `tray_vision_ok`, `tray_status`, `tray_candidate_count`, `tray_point_count`, and `tray_max_grid_residual_px`.
- Produces ROS image topic `/letbe/vision/annotated` from `planner_node`.

- [ ] **Step 1: Write the failing placement-source test**

Create `test_visual_tray_placement.cpp`. Build a valid tray result without image detection by setting `ok=true`, `columns=10`, `rows=14`, and this homography:

```cpp
tray.grid_to_pixel = cv::Matx33d(
    10.0, 0.0, 100.0,
    0.0, -20.0, 500.0,
    0.0, 0.0, 1.0);
```

Use a simple affine `pick_transform` and a deliberately different static `place_transform`, then cover:

```cpp
TEST(VisualTrayPlacementTest, StaticModeUsesPlaceTransform) {
  AppConfig config;
  config.execution.use_visual_tray = false;
  config.calibration.place_transform = Affine(2, 0, 10, 0, 3, 20);
  cv::Point2d robot;
  cv::Point2d pixel;
  std::string error;
  ASSERT_TRUE(ResolvePlaceRobotPoint(
      config, nullptr, cv::Point2d(4, 5), &robot, &pixel, &error));
  EXPECT_DOUBLE_EQ(robot.x, 18);
  EXPECT_DOUBLE_EQ(robot.y, 35);
}

TEST(VisualTrayPlacementTest, VisualModeSwapsBoardAxesAndSupportsHalfGrid) {
  AppConfig config;
  config.execution.use_visual_tray = true;
  config.calibration.pick_transform = Affine(1, 0, 1, 0, 1, 2);
  config.calibration.place_transform = Affine(0, 0, 9999, 0, 0, 9999);
  const TrayGridResult tray = MakeTray();
  cv::Point2d robot;
  cv::Point2d pixel;
  std::string error;
  ASSERT_TRUE(ResolvePlaceRobotPoint(
      config, &tray, cv::Point2d(6.5, 4.5),
      &robot, &pixel, &error)) << error;
  // grid_x=board_y=4.5; grid_y=board_x=6.5
  EXPECT_NEAR(pixel.x, 145.0, 1e-9);
  EXPECT_NEAR(pixel.y, 370.0, 1e-9);
  EXPECT_NEAR(robot.x, 146.0, 1e-9);
  EXPECT_NEAR(robot.y, 372.0, 1e-9);
}

TEST(VisualTrayPlacementTest, VisualModeNeverFallsBack) {
  AppConfig config;
  config.execution.use_visual_tray = true;
  config.calibration.place_transform = Affine(1, 0, 123, 0, 1, 456);
  cv::Point2d robot;
  cv::Point2d pixel;
  std::string error;
  EXPECT_FALSE(ResolvePlaceRobotPoint(
      config, nullptr, cv::Point2d(1, 1), &robot, &pixel, &error));
  TrayGridResult failed;
  EXPECT_FALSE(ResolvePlaceRobotPoint(
      config, &failed, cv::Point2d(1, 1), &robot, &pixel, &error));
}
```

Define the small `Affine(...)` and `MakeTray()` helpers in the test file. Register the test with `catkin_add_gtest` and link it to `letbe_core` plus OpenCV.

- [ ] **Step 2: Run the new test and confirm it fails**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe tests
./devel/lib/letbe/test_visual_tray_placement
```

Expected: compilation fails because `ResolvePlaceRobotPoint` is not declared.

- [ ] **Step 3: Implement the single placement-source resolver**

Implement the exact resolver declared above. Its branches must be:

```cpp
if (!config.execution.use_visual_tray) {
  *place_mm = ApplyPlanarTransform(
      config.calibration.place_transform, place_board.x, place_board.y);
  return IsFinitePoint(*place_mm);
}
if (tray == nullptr || !tray->ok) {
  return Fail("visual tray mapping is unavailable", error);
}
if (!calibration::MapTrayGridPoint(
        *tray, place_board.y, place_board.x, tray_pixel, error)) {
  return false;
}
*place_mm = ApplyPlanarTransform(
    config.calibration.pick_transform, tray_pixel->x, tray_pixel->y);
return IsFinitePoint(*place_mm);
```

Use ordinary explicit error assignments instead of introducing a new generic `Fail` framework if no such helper exists. Static mode may leave `tray_pixel` as NaN; visual mode must populate it.

Change `BuildCommandForPair` and `BuildCommands` to accept a `const TrayGridResult*` and call this resolver exactly once per candidate command. Both legacy and `assignment_only` path-optimization branches must pass the same current-frame pointer.

- [ ] **Step 4: Integrate tray detection into required and advanced processing**

Add one private method to avoid duplicating required/advanced logic:

```cpp
bool VisionPipeline::PrepareTrayForFrame(
    const cv::Mat& working,
    VisionResult* result,
    calibration::TrayGridResult* tray) const;
```

Behavior:

- when disabled, set `tray_vision_enabled=false` and return true without detection;
- when enabled, call `DetectTrayGrid(working)`, copy diagnostics into `VisionResult`, and overlay `DrawTrayGridResult(result->annotated, *tray)`;
- append one short image status line such as `tray=140/140 residual=0.804px` or `tray=INCOMPLETE_GRID candidates=...`;
- when detection fails, return false, set `result->gate.ready=false`, set `result->gate.block_reason` to `TRAY_GRID_FAILED:<status>`, clear placements/commands, and let `Process` return true with `execution_ready=false` so the planner safely waits for another frame;
- when successful, pass the local tray result into `BuildCommands`.

Call the helper in both `Process` and `ProcessAdvanced`. Tray failure must never return a partly built command list.

- [ ] **Step 5: Publish and log the annotated runtime result**

In `planner_node.cpp`:

- add `image_transport::Publisher annotated_pub_` and advertise
  `/letbe/vision/annotated` with queue size 1 during `Init`;
- after every `VisionPipeline` call, publish non-empty `result.annotated` as BGR8;
- log `placement_source=visual_tray` with point count/residual when enabled;
- include tray status in the throttled blocked log;
- keep the existing HighGUI confirmation and debug-file behavior unchanged.

Do not add another image file stream or video writer.

- [ ] **Step 6: Run focused and existing vision tests**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe tests
./devel/lib/letbe/test_visual_tray_placement
./devel/lib/letbe/test_vision_execution_gate
./devel/lib/letbe/test_required_precomputed_strategy
./devel/lib/letbe/test_z_shape_reference_points
```

Expected: all pass. The visual test proves axis swapping and strict no-fallback; strategy tests prove the 14×10 plan is unchanged.

---

### Task 4: Add strict in-memory tray verification endpoints to the existing UI node

**Files:**

- Modify: `src/letbe/src/calibration_ui_node.cpp`

**Interfaces:**

- Consumes: `DetectTrayGrid`, `MapTrayGridPoint`, `pick_transform`, `place_z_model`, and existing `CallMoveLine`/xArm preparation.
- Produces:
  - `POST /api/tray-verify/capture`
  - `POST /api/tray-verify/select`
  - `POST /api/tray-verify/move-safe`
  - `POST /api/tray-verify/descend`
- Produces tray verification status under `/api/status`.
- Consumes runtime annotated topic `/letbe/vision/annotated` and places it in the existing `latest_debug_` slot.

- [ ] **Step 1: Add the smallest in-memory state and fresh-frame mechanism**

Include `letbe/tray_grid_mvp.h`. Add one `TrayVerificationState` private struct in `calibration_ui_node.cpp`:

```cpp
struct TrayVerificationState {
  std::uint64_t generation = 0;
  bool valid = false;
  calibration::TrayGridResult grid;
  cv::Mat captured_frame;
  int selected_x = 0;
  int selected_y = 0;
  bool safe_move_completed = false;
  int safe_x = -1;
  int safe_y = -1;
  double safe_z = 0.0;
  cv::Point2d safe_robot_xy;
};
```

Add `latest_frame_sequence_`, increment it in `ImageCallback`, and notify a new `fresh_frame_ready_` condition variable on every accepted frame. Implement:

```cpp
bool WaitForFrameAfter(std::uint64_t sequence,
                       cv::Mat* frame,
                       std::string* error);
```

It waits at most 5 seconds for `latest_frame_sequence_ > sequence`, clones exactly one frame, and returns `CAMERA_TIMEOUT` without altering a valid result. Capture start itself is responsible for invalidating the prior state before the wait.

Subscribe to `/letbe/vision/annotated`; its callback clones the image into `latest_debug_`. This makes the already-present formal-run debug pane display the planner result without adding storage.

- [ ] **Step 2: Factor standby movement without duplicating xArm preparation**

Extract the body of `HandleMoveStandby` into:

```cpp
bool MoveToStandby(std::array<double, 6>* target,
                   std::string* error);
```

Both the old endpoint and tray capture call this helper. It continues to use the existing `CallMoveLine`, which already performs clear-error, motion-enable, mode 0, and state 0. Do not add a second xArm client or motion implementation.

- [ ] **Step 3: Implement capture and selection endpoints**

Serialize all four tray verification handlers with one `tray_verify_request_mutex_` using `std::try_to_lock`; return HTTP 409 `TRAY_VERIFY_BUSY` for concurrent actions.

`HandleTrayVerifyCapture` must:

1. increment generation and clear `valid`, `safe_move_completed`, stored grid/frame, and debug image;
2. call `MoveToStandby`;
3. read the frame sequence after the move returns;
4. call `WaitForFrameAfter` to obtain a strictly newer frame;
5. call `DetectTrayGrid` once;
6. reject every non-OK result with HTTP 422 and the detector status as `error_code`;
7. on success store the result/frame, select `(0,0)`, draw the selected preview, and return:

```json
{
  "generation": 1,
  "points": 140,
  "candidates": 299,
  "columns": 10,
  "rows": 14,
  "mean_x_spacing_px": 31.0,
  "mean_y_spacing_px": 31.1,
  "max_residual_px": 0.81,
  "selected": [0, 0]
}
```

`HandleTrayVerifySelect` must require the current generation plus integer `grid_x` 0–9 and `grid_y` 0–13. On success, update selection, clear the safe-move flag, redraw from `captured_frame`, and return the mapped pixel. A stale generation returns HTTP 409 `STALE_TRAY_GENERATION`.

- [ ] **Step 4: Implement safe-height and descent endpoints**

Create one private XY helper used by both motion handlers:

```cpp
bool TrayVerificationRobotXY(const TrayVerificationState& state,
                             int grid_x,
                             int grid_y,
                             cv::Point2d* pixel,
                             cv::Point2d* robot_xy,
                             std::string* error) const;
```

It calls `MapTrayGridPoint(state.grid, grid_x, grid_y)` and then the existing `pick_transform`; it never reads `place_transform`.

`HandleTrayVerifyMoveSafe` must require finite `safe_z` and finite
`clearance_mm > 0` in addition to the current generation/selection, then
calculate:

```cpp
const double descend_z =
    EvaluateHeightModel(config.move_service.place_z_model,
                        robot_xy.x, robot_xy.y) + clearance_mm;
```

Reject `safe_z <= descend_z` as `UNSAFE_SAFE_Z`. Move with
`{robot_x, robot_y, safe_z, place_roll_rad, place_pitch_rad, pick_yaw_rad}`.
After motion succeeds, store `safe_z` and mark safe completion only if generation
and selection are still unchanged.

`HandleTrayVerifyDescend` must require the same generation and selected coordinate, `safe_move_completed=true`, matching `safe_x/safe_y`, and finite `clearance_mm > 0`. Recompute XY from the same stored grid and calculate:

```cpp
target_z = EvaluateHeightModel(
    config.move_service.place_z_model, robot_x, robot_y) + clearance_mm;
```

Reject `target_z >= state.safe_z` as `UNSAFE_DESCENT_TARGET`. Otherwise move once
with the same place orientation and return grid, pixel, robot XY, target pose,
and clearance. It must not call any suction service.

- [ ] **Step 5: Expose status and invalidate unsafe state**

Add this compact object to `/api/status`:

```json
"tray_verification": {
  "generation": 1,
  "valid": true,
  "points": 140,
  "status": "OK",
  "selected": [0, 0],
  "safe_move_completed": false
}
```

Register the four routes in `HandleHttp`. Clear `safe_move_completed` when the generic standby endpoint is called. Camera stop or a new failed capture must leave `valid=false`; node restart naturally loses all state. Do not write any verification images to disk.

Route camera stop through a small `HandleStopCamera()` wrapper that invalidates
the tray verification state before calling the existing `HandleStopProcess`.
Before either verification motion, also require the latest camera frame age to
be at most 2 seconds; return `CAMERA_FRAME_STALE` otherwise. This covers a
physically disconnected camera even when its launch process still exists.

- [ ] **Step 6: Build and exercise non-motion guards without hardware**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

With camera/xArm unavailable, run in another terminal:

```bash
curl -s -X POST http://127.0.0.1:8088/api/tray-verify/select \
  -d 'generation=0&grid_x=0&grid_y=0'
curl -s -X POST http://127.0.0.1:8088/api/tray-verify/descend \
  -d 'generation=0&grid_x=0&grid_y=0&clearance_mm=10'
```

Expected: structured errors such as `TRAY_NOT_READY` or `SAFE_MOVE_REQUIRED`; no xArm move service is called. Stop the launched UI after the check.

---

### Task 5: Add the two compact frontend controls and their state transitions

**Files:**

- Modify: `src/letbe/src/calibration_ui_node.cpp`
- Modify: `src/letbe/web/calibration_ui/run.html`
- Modify: `src/letbe/web/calibration_ui/run.js`
- Modify: `src/letbe/web/calibration_ui/index.html`
- Modify: `src/letbe/web/calibration_ui/app.js`
- Modify: `src/letbe/web/calibration_ui/styles.css`

**Interfaces:**

- Consumes: `/api/run/config`, existing config save/start endpoints, `/api/status`, and the four tray verification endpoints.
- Produces: `data-path="execution/use_visual_tray"` checkbox in the existing config submission.

- [ ] **Step 1: Return the placement-source value from run config**

In `RunFieldValueJson`, support `execution/use_visual_tray`. In `HandleRunConfig`, add a top-level object:

```json
"placement_source": {
  "use_visual_tray": false
}
```

Do not add the field to the long generated parameter accordion, because the page will provide one prominent shared control and must not show two copies of the same Boolean.

- [ ] **Step 2: Add the formal-run placement-source card**

Inside `.run-actions`, before the required and advanced cards, add:

```html
<div class="placement-source-card">
  <div>
    <h2>放置坐标来源</h2>
    <label class="switch-row">
      <input id="useVisualTray" type="checkbox"
             data-path="execution/use_visual_tray" data-type="bool">
      使用视觉识别托盘
    </label>
  </div>
  <div>
    <div id="placementSourceState" class="source-state">当前：静态放置标定</div>
    <div id="visualTrayWarning" class="source-warning" hidden>
      托盘识别失败时禁止运行，不会回退旧坐标。
    </div>
  </div>
</div>
```

In `loadRunConfig`, set the checkbox from `data.placement_source.use_visual_tray`. Existing `collectParams()` then includes it automatically.

Add `renderPlacementSource()` and call it after config load, on checkbox change, and from `renderStatus`. It updates text/warning and sets `useVisualTray.disabled = runStatus.runtime.running`.

Starting required, advanced, or vision-check already calls `collectParams`; do not add three separate Boolean payloads.

- [ ] **Step 3: Split the place tab into two responsive cards**

Wrap the current place toolbar/table in a `place-card legacy-place-card`. Add a sibling `place-card tray-verify-card` with these exact controls:

```html
<h2>视觉托盘验证</h2>
<button id="captureTrayVerify">拍照并识别托盘</button>
<div id="trayVerifyStatus" class="tray-verify-status">尚未识别</div>
<div class="tray-verify-inputs">
  <label>托盘 X（向左）
    <input id="trayGridX" type="number" value="0" min="0" max="9" step="1">
  </label>
  <label>托盘 Y（向上）
    <input id="trayGridY" type="number" value="0" min="0" max="13" step="1">
  </label>
  <label>下降间隙 mm
    <input id="trayClearance" type="number" value="10" min="0.1" step="0.5">
  </label>
</div>
<div class="button-row">
  <button id="moveTraySafe" disabled>移动到点上方</button>
  <button id="descendTrayVerify" disabled>下降验证</button>
</div>
<div class="hint">先到安全高度，确认后再下降；验证过程不会开启吸盘。</div>
```

Keep the existing place table inside the legacy card; do not change its IDs or calibration behavior.

- [ ] **Step 4: Implement client-side generation and button gating**

Extend the existing `app` object:

```javascript
trayVerify: {
  generation: 0,
  valid: false,
  safeMoved: false,
  busy: false,
},
```

Add one `renderTrayVerifyControls()` that disables both motion buttons unless `valid && !busy`, and disables descend unless `safeMoved && valid && !busy`.

Button behavior:

- capture: clear local state first, call `/api/tray-verify/capture`, store generation, show `140/140` and residual, refresh debug image;
- X/Y change: immediately clear `safeMoved`; when a valid generation exists, call `/api/tray-verify/select` with generation and both integers, then refresh debug image;
- safe move: validate integer ranges, finite `safeZ`, and finite clearance `>0`,
  call `/api/tray-verify/move-safe` with both `safe_z` and `clearance_mm`, then
  set `safeMoved=true` only on success;
- descend: validate finite clearance `>0`, call `/api/tray-verify/descend` with generation, grid coordinate, and clearance; never set `safeMoved` locally before the safe endpoint succeeds.

All actions go through the existing `safeAction`; use a small `busy` `try/finally` wrapper so double clicks cannot queue motions.

When polling `/api/status`, if the backend generation/valid/safe flags differ from the local state, update the local state and buttons. This ensures a generic standby action or failed capture immediately disables descent.

- [ ] **Step 5: Add minimal responsive CSS**

Add:

```css
.placement-source-card {
  grid-column: 1 / -1;
  display: grid;
  grid-template-columns: minmax(220px, 1fr) minmax(280px, 1fr);
  gap: 12px;
  align-items: center;
}

.place-layout {
  display: grid;
  grid-template-columns: minmax(0, 1.6fr) minmax(300px, 0.8fr);
  gap: 12px;
}

.place-card {
  min-width: 0;
  border: 1px solid var(--line);
  border-radius: 8px;
  padding: 12px;
  background: #fff;
}
```

At the existing `max-width: 900px` media query, set both `.placement-source-card` and `.place-layout` to one column. Reuse existing button, label, hint, and status colors; add no new visual framework.

- [ ] **Step 6: Run static frontend checks**

Run:

```bash
cd /home/lhy/xarm_ws
node --check src/letbe/web/calibration_ui/run.js
node --check src/letbe/web/calibration_ui/app.js
rg -n 'useVisualTray|placementSourceState|captureTrayVerify|moveTraySafe|descendTrayVerify' \
  src/letbe/web/calibration_ui/run.html \
  src/letbe/web/calibration_ui/index.html \
  src/letbe/web/calibration_ui/run.js \
  src/letbe/web/calibration_ui/app.js
```

Expected: both JavaScript files pass syntax checking and every ID appears in both markup and its matching script.

---

### Task 6: Full regression, offline image proof, and controlled live handoff

**Files:**

- Verify only; change production files only if a test exposes a defect within this feature.

**Interfaces:**

- Consumes all previous tasks.
- Produces build/test evidence and a staged live-validation checklist; it does not authorize automatic robot motion.

- [ ] **Step 1: Run the complete build and test suite**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
catkin_make run_tests_letbe
catkin_test_results build/test_results/letbe
```

Expected: build exit code 0; test summary reports zero failures and zero errors.

- [ ] **Step 2: Re-run the real saved tray image and inspect outputs**

Run:

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
rosrun letbe tray_grid_mvp_node \
  _input_image:=/home/lhy/xarm_ws/src/letbe/bd/runtime/tray_mvp/20260802/raw_exp25_gain15.png \
  _output_dir:=/tmp/letbe_tray_runtime_verify
```

Expected console/result CSV:

- status `OK`;
- 10 columns, 14 rows, 140 points;
- bottom-right `(0,0)` and top-left `(9,13)`;
- maximum residual no greater than 2 px.

Inspect `/tmp/letbe_tray_runtime_verify/tray_grid_annotated.png`; temporary output remains under `/tmp` and does not consume the project disk area.

- [ ] **Step 3: Perform browser-only verification before connecting motion**

Launch the UI and verify:

1. run page shows one placement-source card above both task cards;
2. checkbox persists through “保存参数” and page reload;
3. checkbox locks while runtime status is running;
4. place tab shows two cards side by side on desktop and stacked below 900 px;
5. tray motion buttons start disabled;
6. invalid or stale calls show an error and never enable descend;
7. no new image batch is created under `src/letbe`.

- [ ] **Step 4: Stop and request user participation for live validation**

Tell the user to connect the camera and xArm, place the empty tray fully in view, and confirm the workspace is clear. Do not continue until the user says the scene is ready.

- [ ] **Step 5: Validate live detection without motion**

With the user watching the live feed:

1. start camera at the user-selected exposure/gain and start rectified output;
2. start xArm;
3. click “拍照并识别托盘” only;
4. verify the response reports 140/140 and residual at most 2 px;
5. show the user the debug image with tiny centers and selected `(0,0)`.

If detection fails, stop here and adjust only the existing detector constants after collecting one representative frame; do not loosen the complete-grid rule.

- [ ] **Step 6: Validate the safe-height axis mapping**

After explicit user confirmation for each move, test in this order:

1. `(0,0)` right-bottom;
2. `(4,6)` or `(5,7)` near center;
3. `(9,13)` left-top.

For all three, use only “移动到点上方”. If any direction is reversed, stop and fix the `board_x/grid_y`, `board_y/grid_x` adapter before any descent.

- [ ] **Step 7: Validate descent and then vision-check mode**

After the user confirms each safe-height position, descend at the default 10 mm clearance and record visible XY error. Return to standby between points if needed and recapture whenever the tray moves.

Finally enable “使用视觉识别托盘” and run only “视觉预检运行”. Verify logs say `placement_source=visual_tray`, the tray reports 140/140, and no static `place_transform` fallback appears. Do not start a real required/advanced抓放 run without a separate user instruction.
