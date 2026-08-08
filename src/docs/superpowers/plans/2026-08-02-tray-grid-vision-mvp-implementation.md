# Tray Grid Vision MVP Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Detect all 10×14 raised circular tray points in the saved rectified image, assign coordinates from the bottom-right origin, and write a mask, a tiny-red-dot annotation, and a CSV without touching the robot or runtime configuration.

**Architecture:** Add one ROS-independent OpenCV detector to `letbe_calibration` and one offline command-line executable. Candidate ellipses are extracted from locally enhanced dark circular structure, then a two-axis regular-lattice fit selects and labels the tray grid; the executable only handles image/result I/O.

**Tech Stack:** C++17, OpenCV 4, GoogleTest/catkin, existing `letbe_calibration` library.

## Global Constraints

- Use only the saved 1280×720 rectified image for this MVP.
- Do not connect to or move the xArm, start a camera, modify the frontend, or write calibration/runtime YAML.
- Treat the detected 10×14 circles as measurements; do not silently fill a missing point by interpolation.
- Grid `(0,0)` is the bottom-right circle; X increases left and Y increases upward.
- Preserve subpixel centers in data; draw only a 1–2 px solid red point at each center.
- Keep all generated files under `src/letbe/bd/runtime/tray_mvp/20260802/`.
- The workspace has no usable Git metadata, so commit steps are intentionally replaced with local verification checkpoints.

---

### Task 1: Define and test the tray-grid detector contract

**Files:**
- Create: `src/letbe/include/letbe/tray_grid_mvp.h`
- Create: `src/letbe/test/test_tray_grid_mvp.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: a non-empty `CV_8UC3` rectified BGR `cv::Mat`.
- Produces: `TrayGridResult DetectTrayGrid(const cv::Mat&, const TrayGridOptions&)` and `cv::Mat DrawTrayGridResult(const cv::Mat&, const TrayGridResult&)`.

- [ ] **Step 1: Add the public data contract**

```cpp
struct TrayGridOptions {
  int expected_columns = 10;
  int expected_rows = 14;
  double min_area_px = 12.0;
  double max_area_px = 180.0;
  double min_axis_ratio = 0.55;
  double max_spacing_relative_error = 0.20;
  double max_grid_residual_px = 2.0;
};

struct TrayGridPoint {
  int grid_x = -1;
  int grid_y = -1;
  cv::Point2d center;
  cv::RotatedRect ellipse;
  double fit_residual_px = 0.0;
};

struct TrayGridResult {
  bool ok = false;
  std::string status = "NO_GRID";
  int candidate_count = 0;
  int columns = 0;
  int rows = 0;
  double mean_x_spacing_px = 0.0;
  double mean_y_spacing_px = 0.0;
  double max_grid_residual_px = 0.0;
  std::vector<TrayGridPoint> points;
  cv::Mat candidate_mask;
};
```

- [ ] **Step 2: Add failing synthetic tests**

Create a light 720×1280 image with a slightly skewed 10×14 grid of dark anti-aliased rings plus rectangular clutter. Tests must assert:

```cpp
ASSERT_TRUE(result.ok) << result.status;
EXPECT_EQ(result.columns, 10);
EXPECT_EQ(result.rows, 14);
EXPECT_EQ(result.points.size(), 140U);
EXPECT_EQ(FindPoint(result, 0, 0).center, expected_bottom_right);
EXPECT_LT(result.max_grid_residual_px, 1.0);
```

Add separate tests for `INVALID_IMAGE`, one missing circle returning `INCOMPLETE_GRID`, rectangular clutter rejection, and drawing a center as a tiny red point without a red cross arm at radius 3.

- [ ] **Step 3: Register the source placeholder and test target**

Add `src/tray_grid_mvp.cpp` to `letbe_calibration`; add `test_tray_grid_mvp` under `CATKIN_ENABLE_TESTING`, link `letbe_calibration` and OpenCV, and define:

```cmake
LETBE_TRAY_GRID_MVP_IMAGE="${CMAKE_CURRENT_SOURCE_DIR}/bd/runtime/tray_mvp/20260802/raw_exp25_gain15.png"
```

- [ ] **Step 4: Build and confirm the new tests fail for the intended missing implementation**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe tests
```

Expected: link or compile failure identifying missing `DetectTrayGrid`/`DrawTrayGridResult`, not an unrelated existing-project failure.

---

### Task 2: Implement candidate extraction and complete-lattice selection

**Files:**
- Create: `src/letbe/src/tray_grid_mvp.cpp`
- Modify: `src/letbe/test/test_tray_grid_mvp.cpp`

**Interfaces:**
- Consumes: the Task 1 header contract.
- Produces: a complete, uniquely labeled 10×14 `TrayGridResult`, or an explicit closed failure status.

- [ ] **Step 1: Implement candidate extraction minimally**

Use grayscale, 3×3 Gaussian smoothing, elliptical black-hat enhancement, Otsu thresholding, and contour extraction. Keep contours with at least five points, configured area bounds, and configured ellipse axis ratio. Store all retained ellipses and paint them into `candidate_mask`.

```cpp
cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
cv::GaussianBlur(gray, blurred, cv::Size(3, 3), 0.0);
cv::morphologyEx(blurred, blackhat, cv::MORPH_BLACKHAT,
                 cv::getStructuringElement(cv::MORPH_ELLIPSE,
                                           cv::Size(17, 17)));
cv::threshold(blackhat, binary, 0, 255,
              cv::THRESH_BINARY | cv::THRESH_OTSU);
```

If the real ring produces separated arcs, close only with a 3×3 elliptical kernel before contour extraction; do not enlarge the operation until neighboring circles can merge.

- [ ] **Step 2: Implement two-axis grid fitting**

Estimate the dominant near-horizontal and near-vertical neighbor vectors from candidate-center pair differences near the median tray spacing. Generate lattice hypotheses from candidate origins and vector pairs, assign each candidate to its nearest integer lattice coordinate, and retain assignments only within `max_grid_residual_px`.

Score hypotheses in this order:

1. maximum number of unique occupied lattice cells;
2. lowest maximum residual;
3. lowest mean residual.

Require exactly 140 unique assigned cells covering all 10 columns and 14 rows. Otherwise return `INCOMPLETE_GRID`; if two disjoint hypotheses both meet the full requirement with indistinguishable score, return `AMBIGUOUS_GRID`.

- [ ] **Step 3: Normalize orientation and assign public coordinates**

Sort physical image rows from bottom to top and columns from right to left. Re-map the selected lattice so the bottom-right measured point is `(0,0)`, X increases left, and Y increases up. Do not create a `TrayGridPoint` for an unoccupied lattice cell.

- [ ] **Step 4: Add local center refinement**

For each selected ellipse, use Sobel gradients from the original grayscale image inside a 2.5–6.5 px annulus. Keep gradients whose direction has at least 0.65 radial alignment, solve their weighted line intersection, and accept a refinement shift no larger than 2 px. Record the refined center and the distance from the fitted lattice position as `fit_residual_px`.

- [ ] **Step 5: Implement the annotation**

Clone the source image and draw each accepted center with an anti-aliased, radius-1 solid red circle. Draw `(grid_x,grid_y)` text offset from the ring; never draw red lines through the center. Failed results contain no red center markers.

- [ ] **Step 6: Run focused tests and tune only centralized options**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
catkin_make run_tests_letbe_gtest_test_tray_grid_mvp
catkin_test_results build/letbe
```

Expected: all synthetic contract tests pass. Parameter changes remain in `TrayGridOptions`; no values are scattered through the algorithm.

- [ ] **Step 7: Add the real-image regression test**

Read `LETBE_TRAY_GRID_MVP_IMAGE` and assert `OK`, 10 columns, 14 rows, 140 measured points, all centers inside the physical tray bounds `(490,155)`–`(850,635)`, and maximum residual no greater than 2 px. Run the focused tests again and confirm PASS.

---

### Task 3: Add the offline result writer and generate review images

**Files:**
- Create: `src/letbe/src/tray_grid_mvp_node.cpp`
- Modify: `src/letbe/CMakeLists.txt`
- Output: `src/letbe/bd/runtime/tray_mvp/20260802/tray_candidates_mask.png`
- Output: `src/letbe/bd/runtime/tray_mvp/20260802/tray_grid_annotated.png`
- Output: `src/letbe/bd/runtime/tray_mvp/20260802/tray_grid_result.csv`

**Interfaces:**
- Consumes: `tray_grid_mvp_node INPUT_IMAGE OUTPUT_DIRECTORY` and Task 2 detector result.
- Produces: two PNG files, one CSV, console quality metrics, and exit code 0 only for a complete grid.

- [ ] **Step 1: Add CLI argument and failure behavior**

Require exactly two arguments. Return nonzero for unreadable input, failed grid detection, directory/write failure, or incomplete CSV write. Do not start ROS or access YAML.

- [ ] **Step 2: Write the three artifacts**

Use `cv::imwrite` for `candidate_mask` and `DrawTrayGridResult`. Write CSV sorted by `grid_y`, then `grid_x`, with this exact header:

```text
grid_x,grid_y,pixel_x,pixel_y,major_axis_px,minor_axis_px,fit_residual_px,status
```

Write floating-point center values with at least three digits after the decimal. Every emitted row has `status=OK`.

- [ ] **Step 3: Print measurable quality data**

Print `status`, candidate count, accepted count, `columns × rows`, mean X/Y pixel spacing, and maximum residual. This console output is the numerical companion to visual inspection.

- [ ] **Step 4: Build and run the offline MVP**

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
source devel/setup.bash
rosrun letbe tray_grid_mvp_node \
  /home/lhy/xarm_ws/src/letbe/bd/runtime/tray_mvp/20260802/raw_exp25_gain15.png \
  /home/lhy/xarm_ws/src/letbe/bd/runtime/tray_mvp/20260802
```

Expected: exit code 0 and all three output files exist and are non-empty.

- [ ] **Step 5: Inspect mask and annotation at original resolution**

Verify all 140 real rings have one center marker, no colored piece has a marker, red points are visually centered when zoomed, and labels follow right-to-left X / bottom-to-top Y. If visual inspection reveals a mismatch, add a regression assertion before changing detector code.

- [ ] **Step 6: Run proportional final verification**

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
catkin_make run_tests_letbe_gtest_test_tray_grid_mvp
catkin_test_results build/letbe
du -h src/letbe/bd/runtime/tray_mvp/20260802/*
```

Expected: build succeeds, focused test suite has zero failures, and the output footprint is limited to the raw image plus the three requested artifacts.
