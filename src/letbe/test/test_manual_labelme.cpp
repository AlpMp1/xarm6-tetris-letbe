#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/opencv.hpp>

#include "letbe/manual_labelme.h"
#include "letbe/runtime_config.h"
#include "letbe/target.h"
#include "letbe/types.h"
#include "letbe/vision_pipeline.h"
#include "letbe/yaw_candidates.h"

namespace {

std::filesystem::path TempJsonPath(const std::string& name) {
  return std::filesystem::temp_directory_path() / name;
}

void WriteText(const std::filesystem::path& path, const std::string& text) {
  std::ofstream output(path);
  ASSERT_TRUE(output.is_open());
  output << text;
}

TEST(ManualLabelmeTest, LoadsPolygonShapesAsTargetsByColor) {
  const auto path = TempJsonPath("letbe_manual_labelme_basic.json");
  WriteText(path, R"json({
    "version": "5.5.0",
    "imagePath": "frame.png",
    "imageHeight": 480,
    "imageWidth": 640,
    "shapes": [
      {
        "label": "RED",
        "points": [[10, 20], [110, 20], [110, 50], [10, 50]],
        "shape_type": "polygon",
        "description": "letbe_status=0 letbe_raw=0 letbe_updown=false"
      },
      {
        "label": "ORANGE",
        "points": [[200, 100], [260, 100], [260, 160], [200, 160]],
        "shape_type": "polygon"
      }
    ]
  })json");

  letbe::AppConfig config;
  letbe::ManualLabelmeResult result;
  std::string error;
  ASSERT_TRUE(letbe::LoadManualLabelmeTargets(path.string(), config, &result,
                                              &error))
      << error;

  EXPECT_EQ(result.total_targets, 2);
  ASSERT_EQ(result.targets_by_color[letbe::PieceColor::RED].size(), 1u);
  ASSERT_EQ(result.targets_by_color[letbe::PieceColor::ORANGE].size(), 1u);
  const letbe::Target& red = result.targets_by_color[letbe::PieceColor::RED][0];
  EXPECT_EQ(red.color, letbe::PieceColor::RED);
  EXPECT_NEAR(red.rect.center.x, 60.0, 1.0);
  EXPECT_NEAR(red.rect.center.y, 35.0, 1.0);
  EXPECT_TRUE(std::isfinite(red.pick_point.x));
  EXPECT_TRUE(std::isfinite(red.pick_point.y));
}

TEST(ManualLabelmeTest, RejectsUnknownColorLabels) {
  const auto path = TempJsonPath("letbe_manual_labelme_bad_color.json");
  WriteText(path, R"json({
    "version": "5.5.0",
    "imagePath": "frame.png",
    "imageHeight": 480,
    "imageWidth": 640,
    "shapes": [
      {
        "label": "CYAN",
        "points": [[10, 20], [110, 20], [110, 50], [10, 50]],
        "shape_type": "polygon"
      }
    ]
  })json");

  letbe::AppConfig config;
  letbe::ManualLabelmeResult result;
  std::string error;
  EXPECT_FALSE(letbe::LoadManualLabelmeTargets(path.string(), config, &result,
                                               &error));
  EXPECT_NE(error.find("unsupported LabelMe color"), std::string::npos);
}

cv::Point2d PolygonCentroid(const std::vector<cv::Point2d>& polygon) {
  cv::Point2d center;
  for (const cv::Point2d& point : polygon) {
    center += point;
  }
  return center / static_cast<double>(polygon.size());
}

std::vector<cv::Point2d> RotatePolygon(const std::vector<cv::Point2d>& polygon,
                                       double angle_rad) {
  const cv::Point2d center = PolygonCentroid(polygon);
  const double c = std::cos(angle_rad);
  const double s = std::sin(angle_rad);
  std::vector<cv::Point2d> rotated;
  rotated.reserve(polygon.size());
  for (const cv::Point2d& point : polygon) {
    const double dx = point.x - center.x;
    const double dy = point.y - center.y;
    rotated.emplace_back(center.x + c * dx - s * dy,
                         center.y + s * dx + c * dy);
  }
  return rotated;
}

// Build the concave outer-contour polygon of a tetromino whose occupied cells
// are the given (col,row) pairs (col = 0..2, row = 0..1, matching the 2x3 code
// grid bit order used by DecodeStatus), positioned with its top-left at
// (offset_x, offset_y).
std::vector<cv::Point2d> BuildTetrominoPolygon(
    const std::vector<std::pair<int, int>>& cells, double offset_x,
    double offset_y) {
  constexpr int kCell = 100;
  cv::Mat mask = cv::Mat::zeros(cv::Size(3 * kCell + 2, 2 * kCell + 2),
                                CV_8UC1);
  for (const auto& cell : cells) {
    cv::rectangle(mask,
                  cv::Rect(cell.first * kCell, cell.second * kCell, kCell,
                           kCell),
                  cv::Scalar(255), cv::FILLED);
  }
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  const auto largest = std::max_element(
      contours.begin(), contours.end(),
      [](const std::vector<cv::Point>& lhs, const std::vector<cv::Point>& rhs) {
        return cv::contourArea(lhs) < cv::contourArea(rhs);
      });
  std::vector<cv::Point2d> polygon;
  for (const cv::Point& point : *largest) {
    polygon.emplace_back(point.x + offset_x, point.y + offset_y);
  }
  return polygon;
}

letbe::TargetDetector ManualTestDetector() {
  letbe::VisionConfig config;
  config.code_sample_margin_px = 25;
  config.code_sample_min_on_ratio = 0.45;
  return letbe::TargetDetector(config, letbe::StrategyConfig());
}

// A PURPLE L occupying cells (0,0),(1,0),(2,0),(2,1) -> status 39 in the
// canonical code grid; its 180-degree rotation is status 57.
bool DecodeManual(const letbe::TargetDetector& detector,
                  const std::vector<cv::Point2d>& polygon,
                  letbe::PieceColor color,
                  const letbe::ManualTargetMetadata& metadata,
                  letbe::Target* target,
                  std::vector<std::string>* warnings) {
  return detector.CreateManualTarget(polygon, color, metadata, target,
                                     warnings);
}

TEST(ManualLabelmeTest, LPieceOppositeOrientationsDecodeToOppositeUpdownAndYaw) {
  const letbe::TargetDetector detector = ManualTestDetector();
  const std::vector<cv::Point2d> polygon_a =
      BuildTetrominoPolygon({{0, 0}, {1, 0}, {2, 0}, {2, 1}}, 300.0, 200.0);
  const std::vector<cv::Point2d> polygon_b =
      RotatePolygon(polygon_a, CV_PI);

  letbe::Target target_a;
  std::vector<std::string> warnings_a;
  ASSERT_TRUE(DecodeManual(detector, polygon_a, letbe::PieceColor::PURPLE, {},
                           &target_a, &warnings_a));
  letbe::Target target_b;
  std::vector<std::string> warnings_b;
  ASSERT_TRUE(DecodeManual(detector, polygon_b, letbe::PieceColor::PURPLE, {},
                           &target_b, &warnings_b));

  ASSERT_TRUE(target_a.top_face.success);
  ASSERT_TRUE(target_b.top_face.success);
  EXPECT_TRUE(target_a.status_code == 39 || target_a.status_code == 57)
      << "expected a PURPLE L code, got " << target_a.status_code;
  EXPECT_TRUE(target_b.status_code == 39 || target_b.status_code == 57)
      << "expected a PURPLE L code, got " << target_b.status_code;
  EXPECT_NE(target_a.status_code, target_b.status_code);
  EXPECT_NE(target_a.updown, target_b.updown);
  // The 180-degree ambiguity is resolved by updown, so the two physically
  // opposite orientations must produce yaw values roughly 180 degrees apart.
  // minAreaRect has a small intrinsic angle jitter for non-convex L pieces, so
  // the tolerance is a few degrees, not machine epsilon.
  EXPECT_NEAR(std::abs(letbe::ShortestYawDelta(target_a.yaw, target_b.yaw)),
              CV_PI, 0.05);
  EXPECT_TRUE(warnings_a.empty());
  EXPECT_TRUE(warnings_b.empty());
}

TEST(ManualLabelmeTest, WrongColorLabelBlocksWithCodeMismatch) {
  const letbe::TargetDetector detector = ManualTestDetector();
  // A PURPLE L outline labeled YELLOW must not silently guess an orientation.
  const std::vector<cv::Point2d> polygon =
      BuildTetrominoPolygon({{0, 0}, {1, 0}, {2, 0}, {2, 1}}, 300.0, 200.0);
  letbe::Target target;
  std::vector<std::string> warnings;
  ASSERT_TRUE(DecodeManual(detector, polygon, letbe::PieceColor::YELLOW, {},
                           &target, &warnings));
  EXPECT_FALSE(target.top_face.success);
  EXPECT_EQ(target.top_face.failure_code,
            letbe::TopFaceFailureCode::kCodeMismatch);
  EXPECT_FALSE(warnings.empty());
}

TEST(ManualLabelmeTest, ConvexRectangleBlocksWithCodeDecodeFailed) {
  const letbe::TargetDetector detector = ManualTestDetector();
  // A 3x2 rectangle covers all six cells (code 63), which is not a valid
  // coded-piece shape: the orientation cannot be judged from a rectangle.
  const std::vector<cv::Point2d> polygon = {
      {400.0, 300.0}, {700.0, 300.0}, {700.0, 500.0}, {400.0, 500.0}};
  letbe::Target target;
  std::vector<std::string> warnings;
  ASSERT_TRUE(DecodeManual(detector, polygon, letbe::PieceColor::PURPLE, {},
                           &target, &warnings));
  EXPECT_FALSE(target.top_face.success);
  EXPECT_EQ(target.top_face.failure_code,
            letbe::TopFaceFailureCode::kCodeDecodeFailed);
  EXPECT_FALSE(warnings.empty());
}

TEST(ManualLabelmeTest, DecodedPolygonWinsOverStaleMetadata) {
  const letbe::TargetDetector detector = ManualTestDetector();
  // Stale metadata (a BROWN code) must not leak into a polygon that clearly
  // decodes as PURPLE.
  letbe::ManualTargetMetadata metadata;
  metadata.has_status_code = true;
  metadata.status_code = 58;
  metadata.has_updown = true;
  metadata.updown = false;
  const std::vector<cv::Point2d> polygon =
      BuildTetrominoPolygon({{0, 0}, {1, 0}, {2, 0}, {2, 1}}, 300.0, 200.0);
  letbe::Target target;
  std::vector<std::string> warnings;
  ASSERT_TRUE(DecodeManual(detector, polygon, letbe::PieceColor::PURPLE,
                           metadata, &target, &warnings));
  ASSERT_TRUE(target.top_face.success);
  EXPECT_TRUE(target.status_code == 39 || target.status_code == 57);
  EXPECT_NE(target.status_code, 58);
  EXPECT_TRUE(warnings.empty());
}

TEST(ManualLabelmeTest, GateBlocksTargetWhosePolygonFailedToDecode) {
  const letbe::TargetDetector detector = ManualTestDetector();
  const std::vector<cv::Point2d> polygon = {
      {400.0, 300.0}, {700.0, 300.0}, {700.0, 500.0}, {400.0, 500.0}};
  letbe::Target target;
  std::vector<std::string> warnings;
  ASSERT_TRUE(DecodeManual(detector, polygon, letbe::PieceColor::PURPLE, {},
                           &target, &warnings));
  ASSERT_FALSE(target.top_face.success);

  std::map<letbe::PieceColor, std::vector<letbe::Target>> targets;
  targets[letbe::PieceColor::PURPLE].push_back(target);
  const letbe::VisionGateSummary gate =
      letbe::EvaluateVisionExecutionGate(targets, 1, true);
  EXPECT_FALSE(gate.ready);
  EXPECT_NE(gate.block_reason.find("CODE_DECODE_FAILED"), std::string::npos);
}

TEST(ManualLabelmeTest, MatchingDraftAnchorPreservesAutomaticPickAndYaw) {
  const letbe::TargetDetector detector = ManualTestDetector();
  const std::vector<cv::Point2d> polygon = {
      {200.0, 100.0}, {260.0, 100.0}, {260.0, 160.0}, {200.0, 160.0}};

  letbe::ManualTargetMetadata metadata;
  metadata.has_pick_point = true;
  metadata.pick_point = cv::Point2d(217.25, 143.75);
  metadata.has_yaw_rad = true;
  metadata.yaw_rad = 1.234;
  metadata.has_polygon_hash = true;
  metadata.polygon_hash = letbe::ManualTargetPolygonHash(polygon);

  letbe::Target target;
  std::vector<std::string> warnings;
  ASSERT_TRUE(DecodeManual(detector, polygon, letbe::PieceColor::ORANGE,
                           metadata, &target, &warnings));

  EXPECT_NEAR(target.pick_point.x, metadata.pick_point.x, 1e-9);
  EXPECT_NEAR(target.pick_point.y, metadata.pick_point.y, 1e-9);
  EXPECT_NEAR(letbe::ShortestYawDelta(metadata.yaw_rad, target.yaw), 0.0, 1e-9);
  EXPECT_TRUE(warnings.empty());
}

TEST(ManualLabelmeTest, MismatchedDraftAnchorDoesNotUseStalePickAndYaw) {
  const letbe::TargetDetector detector = ManualTestDetector();
  const std::vector<cv::Point2d> polygon = {
      {200.0, 100.0}, {260.0, 100.0}, {260.0, 160.0}, {200.0, 160.0}};

  letbe::ManualTargetMetadata metadata;
  metadata.has_pick_point = true;
  metadata.pick_point = cv::Point2d(217.25, 143.75);
  metadata.has_yaw_rad = true;
  metadata.yaw_rad = 1.234;
  metadata.has_polygon_hash = true;
  metadata.polygon_hash = "definitely_different";

  letbe::Target target;
  std::vector<std::string> warnings;
  ASSERT_TRUE(DecodeManual(detector, polygon, letbe::PieceColor::ORANGE,
                           metadata, &target, &warnings));

  EXPECT_GT(std::hypot(target.pick_point.x - metadata.pick_point.x,
                       target.pick_point.y - metadata.pick_point.y),
            1.0);
  EXPECT_GT(std::abs(letbe::ShortestYawDelta(metadata.yaw_rad, target.yaw)),
            0.1);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
