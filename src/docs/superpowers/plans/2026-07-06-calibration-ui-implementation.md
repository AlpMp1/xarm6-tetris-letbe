# Calibration UI Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a local `letbe` calibration workbench that starts camera/rectified/xArm processes, manages isolated pick/place calibration sessions, captures and extracts pick pixels, records robot poses, fits XY transforms, and writes selected transforms back to `config/app.yaml`.

**Architecture:** Add small reusable C++ calibration modules under `include/letbe/` and `src/`, then keep `calibration_ui_node` as ROS/HTTP orchestration. The frontend is a static single-page tool under `letbe/web/calibration_ui/`, using polling APIs instead of embedding calibration state in the browser.

**Tech Stack:** ROS1 Noetic, C++17, OpenCV, `xarm_msgs`, `image_transport`, POSIX sockets for a local-only HTTP server, plain HTML/CSS/JavaScript.

---

## Execution Notes

- Current `/home/lhy/xarm_ws/src` is not a valid git repository, so worktree creation and per-task commits are not available in this environment.
- No network downloads are used. The HTTP server is implemented locally instead of vendoring `cpp-httplib`.
- Subagents are not used because the current tool policy requires explicit user authorization for delegation; execute inline with review checkpoints.

## File Structure

- Create `include/letbe/calibration_fit.h`: reusable planar fit types and functions.
- Create `src/calibration_fit.cpp`: implementation extracted from `bd/planar_fit.cpp`.
- Modify `bd/planar_fit.cpp`: thin CLI around `calibration_fit`.
- Create `include/letbe/calibration_session.h`: session path, CSV, selection, and fit report data APIs.
- Create `src/calibration_session.cpp`: create isolated pick/place sessions and update rows.
- Create `include/letbe/calibration_config_writer.h`: targeted `app.yaml` transform replacement API.
- Create `src/calibration_config_writer.cpp`: backup, transform block replacement, validation-friendly write.
- Create `include/letbe/pick_square_extractor.h`: reusable orange square extraction API.
- Create `src/pick_square_extractor.cpp`: reusable logic from `bd/square_center_extract.cpp`.
- Modify `bd/square_center_extract.cpp`: thin CLI around `pick_square_extractor`.
- Create `include/letbe/simple_http_server.h`: tiny local HTTP server interface.
- Create `src/simple_http_server.cpp`: local HTTP GET/POST/static/JPEG serving.
- Create `src/calibration_ui_node.cpp`: ROS node, process manager, image stream, robot motion, API handlers.
- Create `letbe/web/calibration_ui/index.html`: workbench structure.
- Create `letbe/web/calibration_ui/styles.css`: dense operational layout.
- Create `letbe/web/calibration_ui/app.js`: API client, state rendering, capture/jog/fit/config actions.
- Create `letbe/launch/calibration_ui.launch`: load config and start UI node.
- Modify `letbe/CMakeLists.txt`: build new libraries, node, tests, install web/launch.
- Create `letbe/test/test_calibration_fit.cpp`: fit behavior tests.
- Create `letbe/test/test_calibration_session.cpp`: session and CSV overwrite tests.
- Create `letbe/test/test_calibration_config_writer.cpp`: targeted YAML write tests.

## Task 1: Planar Fit Library

**Files:**
- Create: `letbe/include/letbe/calibration_fit.h`
- Create: `letbe/src/calibration_fit.cpp`
- Modify: `letbe/bd/planar_fit.cpp`
- Modify: `letbe/CMakeLists.txt`
- Test: `letbe/test/test_calibration_fit.cpp`

- [x] **Step 1: Write failing fit tests**

Create tests that verify:

```cpp
TEST(CalibrationFitTest, FitsAffineFromThreeOrMorePairs)
TEST(CalibrationFitTest, FitsHomographyFromBd1PickPairs)
TEST(CalibrationFitTest, RejectsHomographyWithThreePairs)
```

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe run_tests_letbe_gtest_test_calibration_fit
```

Expected before implementation: compile fails because `letbe/calibration_fit.h` does not exist.

- [x] **Step 2: Implement fit library**

Expose these stable APIs:

```cpp
namespace letbe::calibration {
enum class PlanarModel { kAffine, kHomography };
struct PlanarPair { std::string label; cv::Point2d source; cv::Point2d target; };
struct Residual { std::string label; cv::Point2d predicted; double dx; double dy; double error; };
struct FitReport {
  PlanarModel model;
  cv::Mat matrix;
  std::size_t valid_count;
  double training_rms;
  double training_max;
  std::optional<double> leave_one_out_rms;
  std::vector<Residual> residuals;
};
bool FitPlanar(PlanarModel model, const std::vector<PlanarPair>& pairs, FitReport* report, std::string* error);
std::vector<double> FlattenCoefficients(const FitReport& report);
}
```

- [x] **Step 3: Keep CLI behavior compatible**

Rewrite `bd/planar_fit.cpp` to call `FitPlanar`, preserve arguments, output selected model, RMS, LOO, and YAML snippet.

- [x] **Step 4: Verify**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
rosrun letbe bd_planar_fit --input src/letbe/bd/runtime/bd_rect/place_pairs.csv --model affine --transform-name place_transform
```

Expected: command succeeds and reports affine RMS close to the existing value.

## Task 2: Session, CSV, and Config Writer

**Files:**
- Create: `letbe/include/letbe/calibration_session.h`
- Create: `letbe/src/calibration_session.cpp`
- Create: `letbe/include/letbe/calibration_config_writer.h`
- Create: `letbe/src/calibration_config_writer.cpp`
- Modify: `letbe/CMakeLists.txt`
- Test: `letbe/test/test_calibration_session.cpp`
- Test: `letbe/test/test_calibration_config_writer.cpp`

- [x] **Step 1: Write failing session tests**

Verify:

```cpp
TEST(CalibrationSessionTest, CreatesIndependentPickAndPlaceDirectories)
TEST(CalibrationSessionTest, OverwritesPixelButKeepsRobotPoseAndMarksReview)
TEST(CalibrationSessionTest, WritesCurrentPoseByLabel)
TEST(CalibrationSessionTest, InitializesPlaceTemplateWithNineRows)
```

Expected before implementation: compile fails because session API is missing.

- [x] **Step 2: Implement session manager primitives**

Expose:

```cpp
enum class CalibrationArea { kPick, kPlace };
struct SessionPaths { std::filesystem::path root; std::filesystem::path frames; std::filesystem::path pairs_csv; std::filesystem::path fit_report; std::filesystem::path operation_log; };
SessionPaths CreateSession(const std::filesystem::path& bd_rect_root, CalibrationArea area, const std::string& timestamp);
bool UpsertPixel(SessionPaths paths, const std::string& label, double x, double y, bool* pose_needs_review, std::string* error);
bool UpsertRobotPose(SessionPaths paths, const std::string& label, const std::array<double, 6>& pose, std::string* error);
bool InitPlaceTemplate(SessionPaths paths, std::string* error);
```

- [x] **Step 3: Write failing config writer tests**

Verify:

```cpp
TEST(CalibrationConfigWriterTest, ReplacesOnlyPickTransformBlock)
TEST(CalibrationConfigWriterTest, ReplacesOnlyPlaceTransformBlock)
TEST(CalibrationConfigWriterTest, RejectsInvalidTransformName)
```

- [x] **Step 4: Implement targeted YAML replacement**

Back up `app.yaml`, replace only the selected transform block, write via temporary file plus rename, and return backup path.

- [x] **Step 5: Verify**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
catkin_make --pkg letbe run_tests
```

Expected: new unit tests pass.

## Task 3: Pick Square Extraction Library

**Files:**
- Create: `letbe/include/letbe/pick_square_extractor.h`
- Create: `letbe/src/pick_square_extractor.cpp`
- Modify: `letbe/bd/square_center_extract.cpp`
- Modify: `letbe/CMakeLists.txt`

- [x] **Step 1: Write failing extractor smoke test or CLI compatibility check**

Use the existing rectified frame:

```bash
cd /home/lhy/xarm_ws
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --append /tmp/letbe_pick_extract_test.csv \
  --center-mode top-face \
  --expected-count 5 \
  --debug-output /tmp/letbe_pick_extract_debug.png \
  --mask-output /tmp/letbe_pick_extract_mask.png \
  --top-mask-output /tmp/letbe_pick_extract_topmask.png
```

Expected after refactor: command succeeds and writes rows/images.

- [x] **Step 2: Extract reusable API**

Expose:

```cpp
struct PickExtractorOptions { /* CLI-compatible fields */ };
struct PickDetection { std::string label; cv::Point2d center; bool refined; bool used_rect_fallback; };
struct PickExtractionResult { std::vector<PickDetection> detections; cv::Mat debug_image; cv::Mat formal_mask; cv::Mat top_mask; };
bool ExtractPickSquares(const cv::Mat& bgr, const PickExtractorOptions& options, PickExtractionResult* result, std::string* error);
bool SavePickExtractionToCsv(const std::filesystem::path& csv, const PickExtractionResult& result, std::string* error);
```

- [x] **Step 3: Keep CLI compatible**

`bd_square_center_extract` parses the same arguments and calls the new API.

## Task 4: Backend Node and APIs

**Files:**
- Create: `letbe/include/letbe/simple_http_server.h`
- Create: `letbe/src/simple_http_server.cpp`
- Create: `letbe/src/calibration_ui_node.cpp`
- Modify: `letbe/CMakeLists.txt`

- [x] **Step 1: Implement local HTTP server**

Support `GET`, `POST`, static files, JSON/text/JPEG responses, and request body parsing for `application/x-www-form-urlencoded`.

- [x] **Step 2: Implement node state**

State includes process status, pick/place sessions, selected area/label, latest frame time, latest TCP pose, logs, stale fit flags, and last fit reports.

- [x] **Step 3: Implement process endpoints**

Expose camera, rectified, and xArm start/stop endpoints. Start commands match `COMMON_COMMANDS.md`; stop kills only owned PIDs.

- [x] **Step 4: Implement image and pick capture endpoints**

Subscribe to `camera.color_image_topic`, serve latest JPEG, save frame only on capture, extract pixels, write debug/mask/topmask images, and mark stale fit.

- [x] **Step 5: Implement session and place endpoints**

Create independent directories under `letbe/bd/runtime/bd_rect`, initialize place template, read/update CSV rows, and reject stale session/label writes.

- [x] **Step 6: Implement robot endpoints**

Subscribe to `/xarm/xarm_states`, call `/xarm/move_line`, enforce safe height, fresh pose, selected point, finite target, and jog accumulator limit.

- [x] **Step 7: Implement fit and config endpoints**

Fit pick homography by default, place affine by default, write `fit_report.json`, disable config write when fit stale, and call config writer only after successful fit.

## Task 5: Frontend Workbench

**Files:**
- Create: `letbe/web/calibration_ui/index.html`
- Create: `letbe/web/calibration_ui/styles.css`
- Create: `letbe/web/calibration_ui/app.js`

- [x] **Step 1: Build layout**

Use a top status bar, left device/robot controls, right preview/calibration tabs, and bottom logs. No landing page.

- [x] **Step 2: Implement camera and process controls**

Exposure/gain fields, start/stop camera, start/stop rectified, start/stop xArm, status polling, and logs.

- [x] **Step 3: Implement robot controls**

IP, safe height, jog step, max jog distance, X/Y/Z jog buttons, reset accumulator, move selected point, and current TCP display.

- [x] **Step 4: Implement pick calibration tab**

Create session, round/start label/count controls, HSV panel, live preview, Enter-to-save capture, table, select label, write pose, fit, and write config.

- [x] **Step 5: Implement place calibration tab**

Create session, initialize default 9 points, edit board coordinates, table, select label, move/write pose, fit, and write config.

- [x] **Step 6: Implement fit/log rendering**

Show old/new coefficients, RMS/max/LOO, residuals, backup path, persistent errors, and stale warnings.

## Task 6: Launch, Build, and Verification

**Files:**
- Create: `letbe/launch/calibration_ui.launch`
- Modify: `letbe/CMakeLists.txt`
- Modify: `letbe/COMMON_COMMANDS.md`

- [x] **Step 1: Add launch file**

Launch loads `config/app.yaml`, passes `app_config_path`, `web_root`, `bd_rect_root`, `workspace_root`, and `http_port`.

- [x] **Step 2: Update commands doc**

Add a short section:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

- [x] **Step 3: Build and run tests**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
catkin_make --pkg letbe run_tests
```

- [x] **Step 4: Launch smoke test**

Run:

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

Expected: node prints `http://localhost:8088`, `/api/status` returns JSON, and the UI loads.

## Self-Review

- Spec coverage: camera controls, rectified controls, xArm IP, jog safety, independent pick/place directories, preview-before-save, HSV parameters, overwrite behavior, fit reports, YAML write, and config backup are covered by Tasks 1-6.
- Deliberate deviation: the backend uses status polling instead of a true WebSocket stream for the first implementation because the repo has no HTTP/WebSocket dependency and network is unavailable. The API remains state-authoritative and local-only.
- Git gap: worktree and commits are impossible until the workspace is attached to a valid git repository.
