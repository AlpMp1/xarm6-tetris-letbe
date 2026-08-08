# HSV 顶面精修 Implementation Plan（实施计划）

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在现有 ROS1/OpenCV C++ 正式视觉链路中，对七类积木强制执行 ROI 自适应 HSV 顶面精修，以精修框重算抓点和 yaw，任一目标失败时禁止生成/执行机械臂命令，并把当前拍照 Z 改为 485 mm。

**Architecture:** 保留现有粗二值化、轮廓分类和 2×3 内码识别，在 `TargetDetector` 粗识别成功后调用独立的 `TopFaceRefiner`。`TopFaceRefiner` 只负责 HSV 和几何；`TargetDetector` 负责身份一致性与抓点重算；`VisionPipeline` 负责整帧执行门禁；报告层保存全部指标和 ROI mask。曝光、增益作为可编辑配置，当前调参与验收基线均为 15/15。

**Tech Stack:** Ubuntu 20.04、ROS1 Noetic、C++17、OpenCV、catkin、GoogleTest、现有本地 HTTP 运行控制台。

## Global Constraints

- YELLOW、PURPLE、GREEN、BLUE、ORANGE、BROWN、RED 七类都必须走顶面精修。
- HSV 只能在现有粗识别和身份识别成功后运行，不参与全图初始检测，不改变粗身份。
- 编码块精修后必须从原有正式二值 mask 重新采样 2×3 内码；禁止从填孔后的 HSV mask 解码。
- 编码块的颜色、解析后的 `status_code` 和 `updown` 必须与粗识别完全一致。
- 精修结果同时替换视觉 yaw 和抓点映射基准，但保留各颜色当前的 legacy/stable 抓点语义。
- 任一目标精修失败时保留诊断目标，但整帧 `execution_ready=false`、`commands.empty()`，禁止粗框回退。
- 不修改橙色正方形标定提取、`calibration.pick_transform`、放置标定、策略或运动补偿语义。
- 当前相机基线为手动曝光 15、增益 15；二者写入 `app.yaml`、可在运行界面修改保存，重启相机后生效。
- `execution.standby_pose` 只把 Z 从 600 改为 485，其他五个分量不变。
- 所有自动和现场视觉测试先保持 `execution.dry_run=true`；任何实际机械臂移动前先通知用户并确认工作区安全。
- 需要用户摆块时先暂停并通知用户；用户通过 `http://localhost:8088/run.html` 查看实时图，确认所有块在视野内后再采集。
- `/home/lhy/xarm_ws` 和 `/home/lhy/xarm_ws/src` 当前都不是有效 Git 工作树；不要执行依赖 commit、branch 或 `git diff` 的步骤。每个任务以测试输出和修改文件清单作为检查点。

---

## File Structure

### 新建文件

- `src/letbe/include/letbe/top_face_refiner.h`：顶面精修纯 C++ 接口。
- `src/letbe/src/top_face_refiner.cpp`：ROI、HSV 主峰、动态阈值、形态学、连通域和几何门禁。
- `src/letbe/test/test_top_face_config.cpp`：顶面配置合法性测试。
- `src/letbe/test/test_top_face_refiner.cpp`：合成图像算法测试。
- `src/letbe/test/test_top_face_detector.cpp`：粗身份保持、精修重解码和失败保留测试。
- `src/letbe/test/test_vision_execution_gate.cpp`：整帧执行门禁测试。
- `src/letbe/src/vision_top_face_replay_node.cpp`：历史素材离线批量回放工具。
- `src/letbe/launch/vision_top_face_replay.launch`：加载正式配置并启动回放工具。

### 修改文件

- `src/letbe/include/letbe/runtime_config.h`：新增 `TopFaceRefineConfig`，删除旧三色平铺字段；新增相机曝光/增益。
- `src/letbe/src/runtime_config.cpp`：读取和验证新配置，约束正式运行不可关闭精修。
- `src/letbe/include/letbe/types.h`：增加精修失败码、逐目标诊断和整帧门禁状态。
- `src/letbe/include/letbe/target.h`、`src/letbe/src/target.cpp`：集成七类精修、身份复核、抓点/yaw 重算和标注。
- `src/letbe/include/letbe/vision_pipeline.h`、`src/letbe/src/vision_pipeline.cpp`：增加纯门禁函数并在 required/advanced 两条链路拒绝失败帧。
- `src/letbe/src/planner_node.cpp`：显式检查 `execution_ready`，失败帧只显示和保存，不执行。
- `src/letbe/src/vision_pick_verify_node.cpp`：真实移动验证前也要求顶面门禁通过。
- `src/letbe/include/letbe/vision_report_io.h`、`src/letbe/src/vision_report_io.cpp`：保存逐目标 HSV CSV 和 ROI mask。
- `src/letbe/src/vision_report_capture_node.cpp`：过程图、摘要、配置快照和 CSV 增加精修详情。
- `src/letbe/include/letbe/runtime_config_writer.h`、`src/letbe/src/runtime_config_writer.cpp`：白名单加入相机与新顶面字段。
- `src/letbe/test/test_runtime_config_writer.cpp`：覆盖三级 YAML 路径和 15/15 写回。
- `src/letbe/src/calibration_ui_node.cpp`：运行配置 API、相机默认值、后端参数校验和失败状态。
- `src/letbe/web/calibration_ui/run.html`、`src/letbe/web/calibration_ui/run.js`：相机 15/15 可编辑保存，新增顶面参数校验。
- `src/letbe/config/app.yaml`：新顶面配置、相机 15/15、拍照 Z=485。
- `src/letbe/CMakeLists.txt`：编译新模块、测试和回放节点。
- `src/letbe/COMMON_COMMANDS.md`：更新 15/15、顶面回放、实时摆块与 dry-run 流程。
- `src/letbe/test/test_vision_report_io.cpp`：诊断文件输出测试。

---

### Task 1: 配置模型、相机基线与合法性门禁

**Files:**
- Modify: `src/letbe/include/letbe/runtime_config.h`
- Modify: `src/letbe/src/runtime_config.cpp`
- Create: `src/letbe/test/test_top_face_config.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Produces: `TopFaceRefineConfig`、`bool ValidateTopFaceRefineConfig(const TopFaceRefineConfig&, std::string*)`。
- Produces: `CameraConfig::color_exposure` 和 `CameraConfig::color_gain`，默认均为 `15.0`。
- Consumed by: Tasks 2、3、4、6、7。

- [ ] **Step 1: 写配置合法性的失败测试**

创建 `test_top_face_config.cpp`，至少包含以下完整断言：

```cpp
#include <gtest/gtest.h>
#include "letbe/runtime_config.h"

namespace letbe {
namespace {

TEST(TopFaceConfigTest, DefaultConfigIsValid) {
  TopFaceRefineConfig config;
  std::string error;
  EXPECT_TRUE(ValidateTopFaceRefineConfig(config, &error)) << error;
}

TEST(TopFaceConfigTest, RejectsEvenMorphologyKernel) {
  TopFaceRefineConfig config;
  config.close_kernel = 4;
  std::string error;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("close_kernel"), std::string::npos);
}

TEST(TopFaceConfigTest, RejectsInvalidRatioOrdering) {
  TopFaceRefineConfig config;
  config.coded_area_ratio_min = 1.1;
  config.coded_area_ratio_max = 0.9;
  std::string error;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("coded_area_ratio"), std::string::npos);
}

TEST(TopFaceConfigTest, RejectsInvalidHsvAndComponentRanges) {
  TopFaceRefineConfig config;
  config.highlight_v_max = 256;
  std::string error;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  config = TopFaceRefineConfig();
  config.min_largest_component_ratio = 1.01;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
}

}  // namespace
}  // namespace letbe
```

- [ ] **Step 2: 运行测试并确认先失败**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_top_face_config
```

Expected: FAIL，因为 `TopFaceRefineConfig` 和测试目标尚不存在。

- [ ] **Step 3: 定义新配置结构并替换旧字段**

在 `runtime_config.h` 中于 `VisionConfig` 之前加入：

```cpp
struct TopFaceRefineConfig {
  bool enabled = true;
  bool required = true;
  int roi_expand_px = 10;
  int highlight_v_max = 230;
  int hist_h_bins = 30;
  int hist_s_bins = 32;
  int default_h_radius = 20;
  int default_s_radius = 20;
  int v_lower_radius = 20;
  int v_upper_radius = 10;
  int red_h_radius = 12;
  int red_s_radius = 12;
  int close_kernel = 5;
  int open_kernel = 3;
  int min_candidate_pixels = 500;
  int min_peak_pixels = 100;
  double min_peak_ratio = 0.05;
  double min_largest_component_ratio = 0.80;
  double max_second_component_ratio = 0.15;
  double max_center_shift_short_side_ratio = 0.35;
  double square_area_ratio_min = 0.35;
  double square_area_ratio_max = 1.05;
  double coded_area_ratio_min = 0.35;
  double coded_area_ratio_max = 1.05;
  double line_area_ratio_min = 0.45;
  double line_area_ratio_max = 1.05;
};

bool ValidateTopFaceRefineConfig(const TopFaceRefineConfig& config,
                                 std::string* error);
```

在 `VisionConfig` 中加入：

```cpp
TopFaceRefineConfig top_face_refine;
```

Task 1 暂时保留旧的 `top_face_refine_green_enabled` 到 `top_face_refine_ratio_max` 字段，并标注为迁移期兼容字段，因为 `target.cpp` 要到 Task 3 才替换旧算法；否则 Task 1 无法独立构建。旧字段和旧读取逻辑在 Task 3 与旧算法一起删除，最终结构只保留新的嵌套配置。

在 `CameraConfig` 中加入：

```cpp
double color_exposure = 15.0;
double color_gain = 15.0;
```

- [ ] **Step 4: 实现纯配置验证函数**

`ValidateTopFaceRefineConfig` 必须逐项检查：

```cpp
const auto fail = [&](const std::string& message) {
  if (error != nullptr) *error = message;
  return false;
};
if (config.roi_expand_px < 0) return fail("top_face_refine/roi_expand_px must be >= 0");
if (config.highlight_v_max < 1 || config.highlight_v_max > 255) return fail("top_face_refine/highlight_v_max must be 1..255");
if (config.hist_h_bins < 1 || config.hist_s_bins < 1) return fail("top_face_refine histogram bins must be positive");
if (config.default_h_radius < 0 || config.default_h_radius > 179 ||
    config.red_h_radius < 0 || config.red_h_radius > 179) return fail("top_face_refine H radius must be 0..179");
if (config.default_s_radius < 0 || config.default_s_radius > 255 ||
    config.red_s_radius < 0 || config.red_s_radius > 255 ||
    config.v_lower_radius < 0 || config.v_lower_radius > 255 ||
    config.v_upper_radius < 0 || config.v_upper_radius > 255) return fail("top_face_refine S/V radius must be 0..255");
if (config.close_kernel < 1 || config.close_kernel % 2 == 0) return fail("top_face_refine/close_kernel must be a positive odd integer");
if (config.open_kernel < 1 || config.open_kernel % 2 == 0) return fail("top_face_refine/open_kernel must be a positive odd integer");
if (config.min_candidate_pixels < 1 || config.min_peak_pixels < 1) return fail("top_face_refine pixel minimums must be positive");
```

对所有比例检查 `std::isfinite(value)`；单值比例必须在 `[0,1]`，面积范围最小值必须 `>0` 且不大于最大值，中心偏移比例必须 `>0`。每个错误字符串包含对应 YAML 字段名。

- [ ] **Step 5: 读取新 ROS 参数并增加正式运行约束**

在 `LoadConfig` 中读取：

```cpp
private_nh.param("camera/color_exposure", config->camera.color_exposure,
                 config->camera.color_exposure);
private_nh.param("camera/color_gain", config->camera.color_gain,
                 config->camera.color_gain);
```

使用前缀 `vision/top_face_refine/` 逐一读取 `TopFaceRefineConfig` 的全部字段。完成 `execution/dry_run` 读取后执行：

```cpp
if (!ValidateTopFaceRefineConfig(config->vision.top_face_refine, error)) {
  return false;
}
if (config->camera.color_exposure < 0.0 || config->camera.color_gain < 0.0) {
  if (error != nullptr) *error = "camera exposure and gain must be non-negative";
  return false;
}
if (!config->execution.dry_run &&
    (!config->vision.top_face_refine.enabled ||
     !config->vision.top_face_refine.required)) {
  if (error != nullptr) {
    *error = "non-dry-run requires vision/top_face_refine enabled=true and required=true";
  }
  return false;
}
```

迁移期继续读取旧平铺字段只为保证 Task 1/2 的旧 `target.cpp` 可构建和运行；正式执行逻辑从 Task 3 起只使用新嵌套配置。ROS 参数服务器允许旧备份存在额外未使用字段。

- [ ] **Step 6: 注册并运行配置测试**

在 `CMakeLists.txt` 的测试区加入 `catkin_add_gtest(test_top_face_config test/test_top_face_config.cpp)` 并链接 `letbe_core` 与 OpenCV。

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_top_face_config
```

Expected: `test_top_face_config` 全部 PASS。

---

### Task 2: 独立 ROI 自适应 HSV 顶面精修器

**Files:**
- Modify: `src/letbe/include/letbe/types.h`
- Create: `src/letbe/include/letbe/top_face_refiner.h`
- Create: `src/letbe/src/top_face_refiner.cpp`
- Create: `src/letbe/test/test_top_face_refiner.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: `VisionConfig` 和粗 `cv::RotatedRect`。
- Produces: `TopFaceRefinement TopFaceRefiner::Refine(const cv::Mat&, const cv::Mat&, const cv::RotatedRect&, PieceColor) const`。
- Produces: `const char* ToCString(TopFaceFailureCode)`，报告层使用稳定英文失败码。

- [ ] **Step 1: 写合成图像失败测试**

测试必须用 HSV 图构造 BGR，避免凭 BGR 目测猜阈值：

```cpp
cv::Scalar BgrFromHsv(unsigned char h, unsigned char s, unsigned char v) {
  cv::Mat hsv(1, 1, CV_8UC3, cv::Scalar(h, s, v));
  cv::Mat bgr;
  cv::cvtColor(hsv, bgr, cv::COLOR_HSV2BGR);
  const cv::Vec3b value = bgr.at<cv::Vec3b>(0, 0);
  return cv::Scalar(value[0], value[1], value[2]);
}
```

创建并执行以下测试：

```cpp
TEST(TopFaceRefinerTest, RemovesBrightSideAndReturnsSquareTop)
TEST(TopFaceRefinerTest, HandlesHueAcrossZeroAndOneSeventyNine)
TEST(TopFaceRefinerTest, RejectsTwoLargeDisconnectedComponents)
TEST(TopFaceRefinerTest, RejectsPeakWithTooFewPixels)
TEST(TopFaceRefinerTest, UsesCodedGeometryProfile)
TEST(TopFaceRefinerTest, UsesRedLineGeometryProfile)
TEST(TopFaceRefinerTest, RejectsExcessiveCenterShift)
TEST(TopFaceRefinerTest, RejectsRoiClippedByImageBoundary)
```

第一项使用 160×160 图：粗框 100×100，60×60 顶面设为 `(H=60,S=180,V=120)`，下方亮侧面设为 `(60,180,245)`，二值候选覆盖二者；断言成功、侧面像素不在最终 mask、精修中心接近顶面中心而不是粗框中心。

色相环绕项把顶面两半分别设为 H=178 和 H=2，断言主色到 H=0 的圆周距离小于 4。多连通域项把两个同面积暗色岛放入一个粗框，形态学核设为 1，断言失败码为 `kMultipleComponents`。

- [ ] **Step 2: 运行测试并确认先失败**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_top_face_refiner
```

Expected: FAIL，因为头文件和实现尚不存在。

- [ ] **Step 3: 定义稳定诊断类型**

在 `types.h` 中加入：

```cpp
enum class TopFaceFailureCode {
  kNone,
  kNotAttempted,
  kDisabled,
  kInvalidInput,
  kRoiClipped,
  kCandidateTooSmall,
  kHsvPeakTooSmall,
  kHsvMaskEmpty,
  kMultipleComponents,
  kAreaRatioInvalid,
  kShapeRatioInvalid,
  kCenterShiftInvalid,
  kCodeDecodeFailed,
  kCodeMismatch
};

const char* ToCString(TopFaceFailureCode code);

struct TopFaceRefinement {
  bool attempted = false;
  bool success = false;
  TopFaceFailureCode failure_code = TopFaceFailureCode::kNotAttempted;
  std::string failure_detail;
  cv::Rect roi;
  cv::RotatedRect refined_rect;
  cv::Vec3d dominant_hsv{-1.0, -1.0, -1.0};
  int h_radius = 0;
  int s_min = 0;
  int s_max = 0;
  int v_min = 0;
  int v_max = 0;
  int candidate_pixels = 0;
  int eligible_pixels = 0;
  int peak_pixels = 0;
  int final_mask_pixels = 0;
  int largest_component_pixels = 0;
  int second_component_pixels = 0;
  double peak_ratio = 0.0;
  double largest_component_ratio = 0.0;
  double second_component_ratio = 0.0;
  double area_ratio = 0.0;
  double shape_ratio = 0.0;
  double center_shift_px = 0.0;
  double center_shift_short_side_ratio = 0.0;
  double coarse_yaw_rad = 0.0;
  double refined_yaw_rad = 0.0;
  double yaw_shift_rad = 0.0;
  int coarse_raw_status_code = 0;
  int coarse_status_code = 0;
  bool coarse_updown = false;
  int refined_raw_status_code = 0;
  int refined_status_code = 0;
  bool refined_updown = false;
  cv::Mat candidate_mask_roi;
  cv::Mat hsv_mask_roi;
  cv::Mat refined_mask_roi;
};
```

`ToCString` 必须固定映射为：`NONE`、`NOT_ATTEMPTED`、`DISABLED`、`INVALID_INPUT`、`ROI_CLIPPED`、`CANDIDATE_TOO_SMALL`、`HSV_PEAK_TOO_SMALL`、`HSV_MASK_EMPTY`、`MULTIPLE_COMPONENTS`、`AREA_RATIO_INVALID`、`SHAPE_RATIO_INVALID`、`CENTER_SHIFT_INVALID`、`CODE_DECODE_FAILED`、`CODE_MISMATCH`。这些字符串进入 UI、CSV 和历史回放汇总，不随中文提示变化。

在 `Target` 中增加 `TopFaceRefinement top_face;`，保留已有 `top_face_refined` 作为兼容显示字段，但其值只能等于 `top_face.success`。

- [ ] **Step 4: 定义精修器接口**

`top_face_refiner.h`：

```cpp
#pragma once

#include <opencv2/opencv.hpp>

#include "letbe/runtime_config.h"
#include "letbe/types.h"

namespace letbe {

class TopFaceRefiner {
 public:
  explicit TopFaceRefiner(const VisionConfig& config);

  TopFaceRefinement Refine(const cv::Mat& source_image,
                           const cv::Mat& binary_mask,
                           const cv::RotatedRect& coarse_rect,
                           PieceColor color) const;

 private:
  VisionConfig config_;
};

}  // namespace letbe
```

- [ ] **Step 5: 实现 ROI 和 HSV 主峰**

`Refine` 按以下精确顺序执行并在每个失败点填入失败码：

1. 校验 BGR、单通道 mask、尺寸一致、受管颜色和非空粗框。
2. 计算未裁剪外扩包围框；若与图像求交后尺寸变化，返回 `kRoiClipped`。
3. 在 ROI 坐标生成粗旋转框 mask，与 `binary_mask(roi)` 求交得到 `candidate_mask_roi`。
4. 候选像素小于 `min_candidate_pixels` 返回 `kCandidateTooSmall`。
5. BGR 转 HSV，仅遍历候选像素且要求 `V < highlight_v_max`，记录 `eligible_pixels`。
6. H bin 使用 `min(hist_h_bins-1, H*hist_h_bins/180)`；S bin 使用 `min(hist_s_bins-1, S*hist_s_bins/256)`。
7. 找最大 bin，`peak_pixels` 同时满足绝对下限和 `peak_pixels/candidate_pixels >= min_peak_ratio`，否则返回 `kHsvPeakTooSmall`。
8. 峰内 S/V 使用算术平均；H 使用 `angle=2*pi*H/180` 的 `atan2(sum(sin),sum(cos))` 圆周平均，并归一到 `[0,180)`。
9. RED 使用 12/12 初始半径，其他颜色使用 20/20；S/V 上下界裁剪到 `[0,255]`。
10. 最终 HSV mask 同时要求候选前景、H 圆周距离、S/V 窗口和 `V < highlight_v_max`。

H 圆周距离必须使用：

```cpp
double HueDistance(double lhs, double rhs) {
  const double direct = std::abs(lhs - rhs);
  return std::min(direct, 180.0 - direct);
}
```

- [ ] **Step 6: 实现形态学、连通域和类型几何门禁**

严格使用顺序 `close -> fill holes -> open -> AND candidate`。随后调用 `connectedComponentsWithStats`，按 `CC_STAT_AREA` 排序非背景组件：

```cpp
largest_component_ratio = largest_pixels / static_cast<double>(final_mask_pixels);
second_component_ratio = second_pixels / static_cast<double>(largest_pixels);
```

最大占比不足或第二大占比超限都返回 `kMultipleComponents`。只保留最大组件后，用 `findNonZero` 和 `minAreaRect` 得到顶面框。

按颜色选面积范围：ORANGE 用 square，RED 用 line，其余五类用 coded。形状比使用现有 `VisionConfig` 的 `square_ratio_*`、`line_ratio_*`、`coded_ratio_*`。面积失败返回 `kAreaRatioInvalid`，形状失败返回 `kShapeRatioInvalid`。

中心偏移计算：

```cpp
const double short_side = std::max(1.0, static_cast<double>(
    std::min(coarse_rect.size.width, coarse_rect.size.height)));
center_shift_px = cv::norm(refined_rect.center - coarse_rect.center);
center_shift_short_side_ratio = center_shift_px / short_side;
```

超过配置返回 `kCenterShiftInvalid`。成功时 `success=true`、`failure_code=kNone`，三个 ROI mask 都保留为 clone。

- [ ] **Step 7: 注册实现并跑单元测试**

把 `src/top_face_refiner.cpp` 加入 `letbe_core`；注册 `test_top_face_refiner` 并链接 `letbe_core`、OpenCV。

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_top_face_refiner
```

Expected: 八个精修器测试全部 PASS。

---

### Task 3: 七类 TargetDetector 集成和身份一致性

**Files:**
- Modify: `src/letbe/include/letbe/runtime_config.h`
- Modify: `src/letbe/src/runtime_config.cpp`
- Modify: `src/letbe/include/letbe/target.h`
- Modify: `src/letbe/src/target.cpp`
- Create: `src/letbe/test/test_top_face_detector.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: `TopFaceRefiner::Refine`。
- Produces: 每个粗识别成功的 `Target` 都保留在颜色 map 中，并携带成功或失败诊断。
- Produces: 成功目标的 `rect`、`yaw`、`code_mat`、`pick_point` 全部基于精修框。

- [ ] **Step 1: 写 detector 合成场景失败测试**

用 3×2、每格 40 px 的连通 tetromino 二值 mask 构造合法码 30、51、39，并给顶面/侧面不同 V。测试：

```cpp
TEST(TopFaceDetectorTest, RefinesAllSevenManagedColors)
TEST(TopFaceDetectorTest, KeepsResolvedCodeAndOrientationAfterRefine)
TEST(TopFaceDetectorTest, ReDecodesFromFormalBinaryMaskNotFilledHsvMask)
TEST(TopFaceDetectorTest, KeepsFailedTargetForDiagnostics)
TEST(TopFaceDetectorTest, MarksCodeMismatchAsFailure)
TEST(TopFaceDetectorTest, RecomputesOrangeAndRedWithoutCallingCodedDecode)
```

`KeepsFailedTargetForDiagnostics` 断言 map 中目标数量不减少、`top_face.success=false`、`rect==coarse_rect`；`RecomputesOrangeAndRedWithoutCallingCodedDecode` 断言两类可成功且 `status_code==0`。

- [ ] **Step 2: 运行测试并确认先失败**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_top_face_detector
```

Expected: FAIL，因为 detector 仍使用旧 V 分位数和三色开关。

- [ ] **Step 3: 用 `TopFaceRefiner` 替换旧本地 HSV helper**

从 `target.cpp` 删除 `HueInRange`、`Percentile`、旧 `BuildTopFaceMaskRoi`、旧 `TopFaceRefineEnabledForColor` 和只服务旧算法的 morphology helper。同时从 `VisionConfig` 和 `LoadConfig` 删除 Task 1 暂时保留的旧平铺顶面字段/ROS 参数读取。`TargetDetector` 增加成员：

```cpp
TopFaceRefiner top_face_refiner_;
```

构造函数初始化为：

```cpp
: vision_config_(vision_config),
  strategy_config_(strategy_config),
  top_face_refiner_(vision_config) {}
```

只要 source image 非空且 `top_face_refine.enabled=true`，七类目标都调用 `TryRefineTopFace`；失败目标仍放入原颜色 map。

- [ ] **Step 4: 严格应用精修几何并复核身份**

`TryRefineTopFace` 先保存粗身份：

```cpp
const PieceColor coarse_color = target->color;
const int coarse_raw = target->raw_status_code;
const int coarse_status = target->status_code;
const bool coarse_updown = target->updown;
const double coarse_yaw = target->yaw;
```

调用 refiner 后，无论成功失败都写入 `target->top_face`。几何阶段失败时不修改粗 Target，并返回 false。

几何成功时复制 Target、替换 `refined.rect`，然后必须调用：

```cpp
SetCodeMat(binary_mask, &refined);
```

这里的参数必须是正式 `binary_mask`，不能是 HSV mask。

对于五类编码块，执行 `DecodeStatus(&refined)`，再从 `kStatusOrientation` 得到 `updown` 并按现有规则修正 yaw。只有以下条件全部成立才通过：

```cpp
refined.color == coarse_color &&
refined.status_code == coarse_status &&
refined.updown == coarse_updown
```

解码本身失败写 `kCodeDecodeFailed`；上述身份不一致写 `kCodeMismatch`。ORANGE 和 RED 不调用 `DecodeStatus`，只保留原色并使用 `SetCodeMat` 重算几何/yaw。

最后清空旧抓点缓存并调用现有 `ComputePickPoint(&refined)`。成功后填入粗/精修身份、yaw shift，设置：

```cpp
refined.top_face.success = true;
refined.top_face_refined = true;
*target = refined;
```

身份、几何和抓点全部通过后，才把 `refined.top_face.refined_mask_roi` 按 `refined.top_face.roi` OR 到调用方提供的整帧 `top_face_mask`。几何成功但内码不一致的 mask 只保留在逐目标诊断中，不能进入整帧“成功顶面”mask。

- [ ] **Step 5: 更新标注规则**

- 尝试过精修：始终画粗框橙色。
- 成功：精修框青色，最终抓点红色，标签追加 `:TF`。
- 失败：粗框改画红色，不画“最终抓点”，标签追加 `:TF_FAIL:<failure-code>`。
- 未提供 source image 的旧重载：保持旧测试用途，不声称精修成功。

- [ ] **Step 6: 注册并运行 detector 测试**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_top_face_detector
```

Expected: 六个 detector 测试全部 PASS。

---

### Task 4: 整帧门禁、planner 和验证节点安全阻断

**Files:**
- Modify: `src/letbe/include/letbe/types.h`
- Modify: `src/letbe/include/letbe/vision_pipeline.h`
- Modify: `src/letbe/src/vision_pipeline.cpp`
- Modify: `src/letbe/src/planner_node.cpp`
- Modify: `src/letbe/src/vision_pick_verify_node.cpp`
- Create: `src/letbe/test/test_vision_execution_gate.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Produces: `VisionGateSummary EvaluateVisionExecutionGate(const std::map<PieceColor, std::vector<Target>>&, int, bool)`。
- Produces: `VisionResult::execution_ready` 和结构化阻断原因。
- Consumed by: planner、vision pick verify、报告层。

- [ ] **Step 1: 写纯门禁失败测试**

定义测试 helper 创建指定数量的 `Target`，并覆盖：

```cpp
TEST(VisionExecutionGateTest, PassesOnlyWhenExpectedCountAndEveryTargetRefined)
TEST(VisionExecutionGateTest, BlocksOneFailedTargetEvenWhenCountIsThirtyFive)
TEST(VisionExecutionGateTest, BlocksIncompleteCount)
TEST(VisionExecutionGateTest, BlocksDisabledRefinement)
TEST(VisionExecutionGateTest, ReportsFailureColorAndCode)
```

第二项必须断言 `total_targets==35` 但 `ready==false`、`failed==1`，防止只看数量的旧逻辑回归。

- [ ] **Step 2: 增加整帧状态类型**

在 `types.h` 中加入：

```cpp
struct VisionGateSummary {
  bool ready = false;
  int expected_targets = 0;
  int total_targets = 0;
  int refinement_attempted = 0;
  int refinement_succeeded = 0;
  int refinement_failed = 0;
  std::string block_reason;
};
```

在 `VisionResult` 中加入：

```cpp
bool execution_ready = false;
VisionGateSummary gate;
```

`vision_pipeline.h` 暴露纯函数：

```cpp
VisionGateSummary EvaluateVisionExecutionGate(
    const std::map<PieceColor, std::vector<Target>>& targets_by_color,
    int expected_targets,
    bool refinement_enabled);
```

- [ ] **Step 3: 实现门禁并接入两条 pipeline**

纯函数只统计 `ManagedPieceColors()`，按以下优先级生成 `block_reason`：

1. `TOP_FACE_REFINEMENT_DISABLED`
2. `TARGET_COUNT_MISMATCH:<actual>/<expected>`
3. `TOP_FACE_REFINEMENT_FAILED:<color>:<failure-code>`
4. 空字符串且 `ready=true`

`Process` 和 `ProcessAdvanced` 在 detector 和排序后立即计算 gate。只要 `gate.ready=false`：

```cpp
result->execution_ready = false;
result->placements.clear();
result->commands.clear();
return true;
```

只有策略、support 验证和 `BuildCommands` 全部成功后才设置 `execution_ready=true`。pipeline 失败返回 false 时仍保持 false。

- [ ] **Step 4: planner 显式拒绝且保留实时确认图**

在 `PlannerNode::ImageCallback` 中把调试图保存移动到视觉处理之后、任何执行 return 之前。确认窗口继续显示失败红框，但 `UpdateVisionConfirmWindow` 只有 `result.execution_ready=true` 时才接受关闭、SPACE、ENTER 或 q 作为执行确认；失败帧关闭窗口后下一帧要重新创建显示。

在数量检查之前加入：

```cpp
if (!result.execution_ready) {
  ROS_WARN_STREAM_THROTTLE(
      1.0, "execution blocked by vision gate: " << result.gate.block_reason
           << ", refined=" << result.gate.refinement_succeeded << "/"
           << result.gate.total_targets);
  return;
}
```

保留原数量门禁作为防御性重复检查。

- [ ] **Step 5: 保护 `vision_pick_verify_node`**

在生成 `PickCandidate` 之前无条件检查：

```cpp
if (!result.execution_ready) {
  ROS_ERROR_STREAM("vision pick verify blocked: " << result.gate.block_reason);
  SaveDebug(result, {});
  ros::shutdown();
  return;
}
```

这样即使 `require_expected_count=false`，HSV 失败时也不能移动机械臂。

- [ ] **Step 6: 注册测试并验证**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_vision_execution_gate
```

Expected: 五个门禁测试全部 PASS。

---

### Task 5: 逐目标诊断文件与视觉报告

**Files:**
- Modify: `src/letbe/include/letbe/vision_report_io.h`
- Modify: `src/letbe/src/vision_report_io.cpp`
- Modify: `src/letbe/src/vision_report_capture_node.cpp`
- Modify: `src/letbe/test/test_vision_report_io.cpp`

**Interfaces:**
- Produces: `bool SaveTopFaceDiagnostics(const path&, const VisionResult&, SaveResult*, string*)`。
- Produces files: `top_face_diagnostics.csv`、`top_face_targets/*.png`。

- [ ] **Step 1: 扩展失败测试**

在 `test_vision_report_io.cpp` 创建一个成功 Target 和一个失败 Target，填充三张 8×8 ROI mask。调用 `SaveImages` 后断言：

```cpp
EXPECT_TRUE(std::filesystem::exists(dir / "top_face_diagnostics.csv"));
EXPECT_TRUE(std::filesystem::exists(
    dir / "top_face_targets/target_001_GREEN_candidate.png"));
EXPECT_TRUE(std::filesystem::exists(
    dir / "top_face_targets/target_001_GREEN_hsv.png"));
EXPECT_TRUE(std::filesystem::exists(
    dir / "top_face_targets/target_001_GREEN_refined.png"));
```

读取 CSV，断言包含 `dominant_h,dominant_s,dominant_v`、`area_ratio`、`center_shift_px`、`yaw_shift_deg`、`failure_code` 和 `CODE_MISMATCH`。

- [ ] **Step 2: 实现统一诊断保存函数**

按 `ManagedPieceColors()` 和 map 内顺序生成稳定 target index。CSV 表头固定为：

```text
index,color,attempted,success,failure_code,failure_detail,dominant_h,dominant_s,dominant_v,h_radius,s_min,s_max,v_min,v_max,candidate_pixels,eligible_pixels,peak_pixels,peak_ratio,final_mask_pixels,largest_component_pixels,second_component_pixels,largest_component_ratio,second_component_ratio,area_ratio,shape_ratio,center_shift_px,center_shift_short_side_ratio,coarse_yaw_deg,refined_yaw_deg,yaw_shift_deg,coarse_raw_status,coarse_status,coarse_updown,refined_raw_status,refined_status,refined_updown
```

CSV 字符串字段使用现有安全转义规则。三张 mask 用目标索引和颜色命名；空 mask 不写文件但不报错。

- [ ] **Step 3: 接入两种报告入口**

`vision_report_io::SaveImages` 在普通过程图之后调用 `SaveTopFaceDiagnostics`。`vision_report_capture_node::SaveShot` 也调用同一函数，避免自己复制 CSV 格式。

更新 `targets.csv` 和 `summary.md`，至少显示：

- `execution_ready`
- `gate.block_reason`
- `refinement_succeeded/total_targets`
- 每目标 `top_face.success` 与失败码
- 粗框中心/尺寸、精修框中心/尺寸

配置快照写入新 `vision/top_face_refine` 全部参数及 `camera/color_exposure`、`camera/color_gain`。

- [ ] **Step 4: 运行报告测试**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_vision_report_io
```

Expected: 原有图片断言和新增 CSV/mask 断言全部 PASS。

---

### Task 6: 配置写回与运行界面

**Files:**
- Modify: `src/letbe/src/runtime_config_writer.cpp`
- Modify: `src/letbe/test/test_runtime_config_writer.cpp`
- Modify: `src/letbe/src/calibration_ui_node.cpp`
- Modify: `src/letbe/web/calibration_ui/run.html`
- Modify: `src/letbe/web/calibration_ui/run.js`

**Interfaces:**
- Consumes: Task 1 的配置结构和验证函数。
- Produces: UI 可读取、编辑、验证、保存相机 15/15 和全部顶面参数。

- [ ] **Step 1: 先扩展 writer 失败测试**

测试 YAML 加入：

```yaml
camera:
  color_exposure: 15
  color_gain: 15
vision:
  top_face_refine:
    enabled: true
    required: true
    roi_expand_px: 10
    highlight_v_max: 230
    close_kernel: 5
```

写回曝光 18、增益 17、`highlight_v_max=225`、`close_kernel=7`，断言三级路径正确替换且相邻注释保持；再断言未知路径继续被拒绝。

- [ ] **Step 2: 更新 writer 白名单**

加入 `camera/color_exposure`、`camera/color_gain` 和设计文档列出的全部 `vision/top_face_refine/*` 字段，类型严格匹配：bool、int 或 double。删除旧三色顶面字段的写权限，使 UI 无法继续生成旧配置。

- [ ] **Step 3: 更新后端字段和值映射**

`RunFieldValueJson` 从 `config_.vision.top_face_refine` 返回全部新值。`HandleRunConfig` 的“HSV 顶面精修”组替换为：总开关、强制开关、ROI、高亮、直方图、HSV 半径、形态学、像素/连通域/中心偏移门禁、三类面积范围。

`HandleRunStatus.defaults` 增加：

```json
{"color_exposure":15.0,"color_gain":15.0}
```

`HandleStartCamera` 未收到表单值时使用 `config_.camera.color_exposure/gain`，并拒绝负数。启动日志打印实际 exposure/gain。

- [ ] **Step 4: 后端执行交叉字段验证**

在写配置前，以当前 `TopFaceRefineConfig` 为基准，把 form 中 `vision/top_face_refine/*` patch 应用到副本，再调用 `ValidateTopFaceRefineConfig`。额外拒绝 `enabled=false && required=true`。错误直接返回 HTTP 400，不先写坏 YAML。

- [ ] **Step 5: 更新前端相机值和通用验证**

`run.html` 的曝光/增益初始 value 改为 15，但真实显示值在 `loadRunConfig`/status 后从后端 defaults 覆盖。两项增加 `data-user-edited` 保护：用户输入后轮询不能覆盖。

`collectParams()` 明确加入：

```javascript
params["camera/color_exposure"] = $("colorExposure").value.trim();
params["camera/color_gain"] = $("colorGain").value.trim();
```

保存配置、启动相机、启动视觉预检前统一调用 `validateRunParams(params)`。该函数检查：

- 曝光/增益为非负有限数；
- histogram bins 和像素下限为正整数；
- morphology 核为正奇数；
- HSV 半径和 `highlight_v_max` 合法；
- 所有 `[0,1]` 比例合法；
- 三组面积下限不大于上限；
- `required=true` 时 `enabled` 不能为 false。

- [ ] **Step 6: 运行 writer 和 JavaScript 语法测试**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_runtime_config_writer
node --check src/letbe/web/calibration_ui/run.js
```

Expected: writer 测试 PASS，Node 输出为空且退出码为 0。

---

### Task 7: 正式配置、485 拍照位与操作文档

**Files:**
- Modify: `src/letbe/config/app.yaml`
- Modify: `src/letbe/COMMON_COMMANDS.md`

**Interfaces:**
- Produces: 现场唯一推荐初始配置。

- [ ] **Step 1: 更新相机和 HSV 配置**

在 `camera` 中写：

```yaml
color_exposure: 15
color_gain: 15
```

把旧三色/V 分位数整段替换成设计规格中的嵌套 `top_face_refine` 配置；注释明确“初始值需经历史回放和新拍帧收紧”“失败禁止粗框回退”。保持当前内码 `code_sample_min_on_ratio: 0.78` 等用户已调好的参数不变。

- [ ] **Step 2: 只改拍照 Z**

把：

```yaml
standby_pose: [330.0, 0.0, 600.0, 3.14, 0.0, 0.0]
```

改成：

```yaml
standby_pose: [330.0, 0.0, 485.0, 3.14, 0.0, 0.0]
```

不得修改相邻运动速度、Z 模型、标定矩阵或抓放补偿。

- [ ] **Step 3: 更新命令文档**

把相机命令中的 14/16 改为 15/15，说明运行界面可保存新值且重启相机生效。增加：

- 顶面失败码和红框含义；
- `execution_ready=false` 时不会执行；
- 历史回放命令；
- 用户摆块时打开 `http://localhost:8088/run.html` 查看实时图；
- dry-run 通过前禁止关闭正式安全门禁。

- [ ] **Step 4: 机械检查配置差异**

Run:

```bash
cd /home/lhy/xarm_ws
rg -n "color_exposure:|color_gain:|top_face_refine:|standby_pose:|code_sample_min_on_ratio:" src/letbe/config/app.yaml
```

Expected: 曝光 15、增益 15、嵌套顶面块存在、standby Z=485、内码比例仍为 0.78。

---

### Task 8: 历史素材批量回放工具

**Files:**
- Create: `src/letbe/src/vision_top_face_replay_node.cpp`
- Create: `src/letbe/launch/vision_top_face_replay.launch`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes params: `input_root`、`output_root`、正式 `app.yaml`。
- Produces: 每帧报告目录和 `replay_summary.csv`。

- [ ] **Step 1: 实现只读回放节点**

节点递归收集文件名严格等于 `00_raw.png` 或 `01_raw_rectified.png` 的图片，按完整路径排序。每张图调用同一个 `VisionPipeline::Process`，输出目录使用输入文件相对父路径的安全化名称，调用 `vision_report_io::SaveImages` 保存结果。

根目录生成：

```text
input_path,total_targets,refinement_attempted,refinement_succeeded,refinement_failed,execution_ready,block_reason,output_directory
```

读取失败、pipeline 返回 false 或保存失败时该帧记录错误并继续下一帧；工具不订阅相机、不创建 service client、不控制机械臂。

- [ ] **Step 2: 添加 launch 和构建目标**

launch 加载 `config/app.yaml`，设置 `strategy/template_path=$(find letbe)/data/t.txt`，默认：

```xml
<arg name="input_root" default="$(find letbe)/vision_report/assets"/>
<arg name="output_root" default="/tmp/letbe_top_face_replay"/>
```

把节点加入 CMake 构建、链接和 install 列表。

- [ ] **Step 3: 全工程构建和自动测试**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
catkin_make run_tests_letbe
catkin_test_results --verbose
```

Expected: 构建成功，所有 letbe 测试通过，`catkin_test_results` 报告 0 failures。

- [ ] **Step 4: 运行历史回放**

Run:

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe vision_top_face_replay.launch output_root:=/tmp/letbe_top_face_replay
```

Expected: 不连接或移动机械臂；生成 `/tmp/letbe_top_face_replay/replay_summary.csv` 和逐帧报告。旧素材中的粗漏识别只记录 `TARGET_COUNT_MISMATCH`，不把它算作 HSV 漏识别。

- [ ] **Step 5: 依据报告调参数并复跑**

只按既定顺序修改 `app.yaml`：HSV 主峰/窗口 → morphology → 质量门禁。每轮把配置快照和 summary 留在独立输出目录，例如 `/tmp/letbe_top_face_replay_r01`、`r02`。不修改内码阈值、标定或粗轮廓参数。

历史回放阶段的通过条件：所有当前粗识别成功的目标都有明确精修成功或结构化失败原因；不得出现空失败原因和粗框静默回退。

---

### Task 9: 联机实时图与多轮 35 块 dry-run 验收

**Files:**
- Runtime artifacts only: `src/letbe/vision_report/assets/session_*`
- No source edits unless测试证据证明前述实现存在缺陷。

**Interfaces:**
- Requires user: 摆放不同轮次、查看实时图、确认全部块在视野中。
- Produces: 至少 10 帧/350 目标的现场验收材料。

- [ ] **Step 1: 在任何运动前请求用户确认**

明确告诉用户：即将启动相机和实时界面；若随后需要机械臂移动到 Z=485，会在移动前再次等待“工作区无人、无障碍”的确认。没有确认不调用 `/api/robot/move-standby` 或任何 xArm 运动服务。

- [ ] **Step 2: 启动控制台并固定本轮成像基线**

Run:

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

让用户打开：

```text
http://localhost:8088/run.html
```

确认页面曝光=15、增益=15；启动相机和 rectified 图。通过页面“实时图”确认画面更新，通过状态栏确认相机连接。相机参数后续可编辑，但本轮验收期间不改。

- [ ] **Step 3: 经用户确认后移动到 Z=485 拍照位**

用户确认工作区安全后，使用页面“回到拍照位姿”。核对页面 pose 为近似：

```text
[330, 0, 485, 3.14, 0, 0]
```

先只检查画面完整性，不启动抓取流程。

- [ ] **Step 4: 逐轮通知用户摆块并确认视野**

每个新摆法执行同一握手：

1. 通知用户“请摆第 N 轮”；
2. 等用户回复摆好；
3. 用户在实时图确认 35 块全部在视野内、没有被图像边缘裁切；
4. 启动“视觉预检运行”或报告采集；
5. 只有实时调试图显示 35/35 且无红色失败框才保存该帧；
6. 保存后通知用户可以调整下一轮。

至少使用 3 种不同摆法并累计保存不少于 10 个完整帧。相同静态摆法至少保留 3 个连续帧，用于统计中心/yaw 抖动。

- [ ] **Step 5: 检查现场验收指标**

汇总 10 帧材料，必须满足：

- `total_targets=35` 共 10/10 帧；
- `refinement_succeeded=35` 共 10/10 帧，即 350/350；
- `execution_ready=true` 共 10/10 帧；
- 编码块粗/精修的颜色、status、updown 全部一致；
- `commands` 只在 pipeline 门禁通过后生成，但 `dry_run=true` 不调用机械臂执行；
- 人工确认青色框只包顶面，红色抓点位于合理顶面位置，侧边不进入精修框。

如果任何一项失败，保持 dry-run，保存失败材料并回到 Task 8 的参数顺序分析；不得直接放宽身份一致或整帧门禁。

---

### Task 10: 最终安全验证与交付检查点

**Files:**
- Modify only if evidence requires: `src/letbe/COMMON_COMMANDS.md`

**Interfaces:**
- Requires separate user approval before any xArm movement test。
- Produces: 可正式启用或继续保持 dry-run 的结论。

- [ ] **Step 1: 请求代码审查并复验**

使用 `superpowers:requesting-code-review` 审查以下重点：七类覆盖、内码采样源、无粗框回退、required/advanced 双门禁、planner 和 pick verify 双重阻断、配置/UI 类型一致、报告完整性。

修正审查问题后重新运行：

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
catkin_make run_tests_letbe
catkin_test_results --verbose
```

- [ ] **Step 2: 只做不下降的吸点上方检查**

得到用户明确批准且工作区安全后，先运行：

```bash
roslaunch letbe vision_pick_verify.launch \
  move_enable:=true \
  move_to_standby:=false \
  descend:=false \
  require_expected_count:=true \
  max_targets:=7 \
  mvvelo:=60.0 \
  mvacc:=150.0
```

选择覆盖七种颜色的代表目标，只移动到目标上方，不下降、不吸取。若 `execution_ready=false`，节点必须拒绝运动。

- [ ] **Step 3: 下降或正式抓取前再次单独批准**

只有用户检查上方位置、过程图和 yaw 后再次明确批准，才允许规划 `descend:=true` 的低速单点验证。完整 34 步正式任务不包含在自动验收中，必须由用户在控制台主动启动。

- [ ] **Step 4: 完成前证据核验**

使用 `superpowers:verification-before-completion`，记录：

- 最后一次 build/test 的退出码与测试数量；
- 历史回放 summary 路径；
- 现场至少 10 帧报告路径和 350/350 汇总；
- 实际使用的 exposure/gain 和 standby pose；
- 是否只完成上方检查、是否进行下降、是否进行正式抓取；
- 所有修改文件清单。

只有证据齐全时才声明软件实现完成；硬件下降或正式运行未获批准时，明确交付为“软件与 dry-run 完成，实机动作待用户批准”。
