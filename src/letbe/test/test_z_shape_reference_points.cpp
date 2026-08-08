#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "letbe/runtime_config.h"
#include "letbe/strategy.h"
#include "letbe/target.h"
#include "letbe/types.h"

namespace letbe {
namespace {

cv::Mat MakeCodedMask(int status_code) {
  constexpr int kCell = 100;
  constexpr int kMargin = 10;
  cv::Mat mask = cv::Mat::zeros(2 * kCell + 2 * kMargin,
                                3 * kCell + 2 * kMargin, CV_8UC1);
  int bit = 0;
  for (int row = 0; row < 2; ++row) {
    for (int col = 0; col < 3; ++col) {
      if ((status_code & (1 << bit)) != 0) {
        cv::rectangle(mask,
                      cv::Rect(kMargin + col * kCell,
                               kMargin + row * kCell, kCell, kCell),
                      cv::Scalar(255), cv::FILLED);
      }
      ++bit;
    }
  }
  return mask;
}

VisionConfig TestVisionConfig() {
  VisionConfig config;
  config.contour_min_area = 1000.0;
  config.contour_max_area = 100000.0;
  config.coded_ratio_min = 1.2;
  config.coded_ratio_max = 1.8;
  config.code_sample_margin_px = 25;
  config.code_sample_min_on_ratio = 0.45;
  config.code_decode_repair_enabled = false;
  return config;
}

StrategyConfig StableStrategyConfig() {
  StrategyConfig config;
  config.reference_point_mode = ReferencePointMode::kStable;
  config.stable_green_enabled = true;
  config.stable_blue_enabled = true;
  config.stable_brown_enabled = true;
  return config;
}

Target DetectSingleTarget(int status_code,
                          PieceColor expected_color,
                          const StrategyConfig& strategy_config) {
  const cv::Mat mask = MakeCodedMask(status_code);
  TargetDetector detector(TestVisionConfig(), strategy_config);
  const std::map<PieceColor, std::vector<Target>> targets =
      detector.Detect(mask, nullptr);
  const auto it = targets.find(expected_color);
  EXPECT_NE(it, targets.end());
  if (it == targets.end() || it->second.empty()) {
    return Target();
  }
  EXPECT_EQ(it->second.size(), 1U);
  return it->second.front();
}

cv::Point2d ProjectImagePointToCode(const Target& target,
                                    const cv::Point2d& image_point) {
  const cv::Mat projected =
      target.src_to_code *
      cv::Mat(cv::Vec3d(image_point.x, image_point.y, 1.0), CV_64F);
  return cv::Point2d(projected.at<double>(0, 0),
                     projected.at<double>(1, 0));
}

std::string TemplatePath() {
  const std::vector<std::filesystem::path> candidates = {
      "/home/lhy/xarm_ws/src/letbe/data/t.txt",
      "/home/lhy/xarm_ws/src/letbe/letbe/data/t.txt",
      "../src/letbe/data/t.txt",
  };
  for (const std::filesystem::path& candidate : candidates) {
    if (std::filesystem::exists(candidate)) {
      return candidate.string();
    }
  }
  return candidates.front().string();
}

void ExpectZShapePlacementsUseCenter(
    const std::vector<PlacementStep>& placements) {
  int z_shape_count = 0;
  for (const PlacementStep& placement : placements) {
    if (placement.color != PieceColor::GREEN &&
        placement.color != PieceColor::BLUE) {
      continue;
    }
    ++z_shape_count;
    EXPECT_TRUE(placement.stable_place_reference_selected)
        << PieceColorToString(placement.color);
    EXPECT_DOUBLE_EQ(placement.board_x, placement.center_board_x)
        << PieceColorToString(placement.color);
    EXPECT_DOUBLE_EQ(placement.board_y, placement.center_board_y)
        << PieceColorToString(placement.color);
  }
  EXPECT_GT(z_shape_count, 0);
}

void ExpectBrownPlacementsUseCenter(
    const std::vector<PlacementStep>& placements) {
  int brown_count = 0;
  for (const PlacementStep& placement : placements) {
    if (placement.color != PieceColor::BROWN) {
      continue;
    }
    ++brown_count;
    EXPECT_TRUE(placement.stable_place_reference_selected)
        << PieceColorToString(placement.color);
    EXPECT_DOUBLE_EQ(placement.board_x, placement.center_board_x)
        << PieceColorToString(placement.color);
    EXPECT_DOUBLE_EQ(placement.board_y, placement.center_board_y)
        << PieceColorToString(placement.color);
  }
  EXPECT_GT(brown_count, 0);
}

TEST(ZShapeReferencePointsTest,
     StableGreenAndBluePickPointsProjectToWholeBoundingRectCenter) {
  const StrategyConfig strategy_config = StableStrategyConfig();

  const Target green =
      DetectSingleTarget(30, PieceColor::GREEN, strategy_config);
  ASSERT_EQ(green.color, PieceColor::GREEN);
  EXPECT_TRUE(green.stable_pick_point_available);
  EXPECT_TRUE(green.stable_pick_point_selected);
  const cv::Point2d green_code =
      ProjectImagePointToCode(green, green.pick_point);
  EXPECT_NEAR(green_code.x, 150.0, 1e-6);
  EXPECT_NEAR(green_code.y, 100.0, 1e-6);

  const Target blue =
      DetectSingleTarget(51, PieceColor::BLUE, strategy_config);
  ASSERT_EQ(blue.color, PieceColor::BLUE);
  EXPECT_TRUE(blue.stable_pick_point_available);
  EXPECT_TRUE(blue.stable_pick_point_selected);
  const cv::Point2d blue_code = ProjectImagePointToCode(blue, blue.pick_point);
  EXPECT_NEAR(blue_code.x, 150.0, 1e-6);
  EXPECT_NEAR(blue_code.y, 100.0, 1e-6);
}

TEST(ZShapeReferencePointsTest, DisabledGreenStableSwitchFallsBackToLegacy) {
  StrategyConfig strategy_config = StableStrategyConfig();
  strategy_config.stable_green_enabled = false;

  const Target green =
      DetectSingleTarget(30, PieceColor::GREEN, strategy_config);
  ASSERT_EQ(green.color, PieceColor::GREEN);
  EXPECT_TRUE(green.stable_pick_point_available);
  EXPECT_FALSE(green.stable_pick_point_selected);

  const cv::Point2d selected_code =
      ProjectImagePointToCode(green, green.pick_point);
  const cv::Point2d legacy_code =
      ProjectImagePointToCode(green, green.legacy_pick_point);
  EXPECT_NEAR(selected_code.x, legacy_code.x, 1e-6);
  EXPECT_NEAR(selected_code.y, legacy_code.y, 1e-6);
  EXPECT_NEAR(selected_code.x, 150.0, 1e-6);
  EXPECT_NEAR(selected_code.y, 50.0, 1e-6);
}

TEST(ZShapeReferencePointsTest,
     StableBrownPickPointsProjectToWholeBoundingRectCenter) {
  const StrategyConfig strategy_config = StableStrategyConfig();

  const Target brown_a =
      DetectSingleTarget(58, PieceColor::BROWN, strategy_config);
  ASSERT_EQ(brown_a.color, PieceColor::BROWN);
  EXPECT_TRUE(brown_a.stable_pick_point_available);
  EXPECT_TRUE(brown_a.stable_pick_point_selected);
  const cv::Point2d brown_a_code =
      ProjectImagePointToCode(brown_a, brown_a.pick_point);
  EXPECT_NEAR(brown_a_code.x, 150.0, 1e-6);
  EXPECT_NEAR(brown_a_code.y, 100.0, 1e-6);

  const Target brown_b =
      DetectSingleTarget(23, PieceColor::BROWN, strategy_config);
  ASSERT_EQ(brown_b.color, PieceColor::BROWN);
  EXPECT_TRUE(brown_b.stable_pick_point_available);
  EXPECT_TRUE(brown_b.stable_pick_point_selected);
  const cv::Point2d brown_b_code =
      ProjectImagePointToCode(brown_b, brown_b.pick_point);
  EXPECT_NEAR(brown_b_code.x, 150.0, 1e-6);
  EXPECT_NEAR(brown_b_code.y, 100.0, 1e-6);
}

TEST(ZShapeReferencePointsTest, DisabledBrownStableSwitchFallsBackToLegacy) {
  StrategyConfig strategy_config = StableStrategyConfig();
  strategy_config.stable_brown_enabled = false;

  const Target brown_false =
      DetectSingleTarget(58, PieceColor::BROWN, strategy_config);
  ASSERT_EQ(brown_false.color, PieceColor::BROWN);
  EXPECT_TRUE(brown_false.stable_pick_point_available);
  EXPECT_FALSE(brown_false.stable_pick_point_selected);

  cv::Point2d selected_code =
      ProjectImagePointToCode(brown_false, brown_false.pick_point);
  cv::Point2d legacy_code =
      ProjectImagePointToCode(brown_false, brown_false.legacy_pick_point);
  EXPECT_NEAR(selected_code.x, legacy_code.x, 1e-6);
  EXPECT_NEAR(selected_code.y, legacy_code.y, 1e-6);
  EXPECT_NEAR(selected_code.x, 150.0, 1e-6);
  EXPECT_NEAR(selected_code.y, 150.0, 1e-6);

  const Target brown_true =
      DetectSingleTarget(23, PieceColor::BROWN, strategy_config);
  ASSERT_EQ(brown_true.color, PieceColor::BROWN);
  EXPECT_TRUE(brown_true.stable_pick_point_available);
  EXPECT_FALSE(brown_true.stable_pick_point_selected);

  selected_code = ProjectImagePointToCode(brown_true, brown_true.pick_point);
  legacy_code =
      ProjectImagePointToCode(brown_true, brown_true.legacy_pick_point);
  EXPECT_NEAR(selected_code.x, legacy_code.x, 1e-6);
  EXPECT_NEAR(selected_code.y, legacy_code.y, 1e-6);
  EXPECT_NEAR(selected_code.x, 150.0, 1e-6);
  EXPECT_NEAR(selected_code.y, 50.0, 1e-6);
}

TEST(ZShapeReferencePointsTest, RequiredStrategyPlacesGreenAndBlueAtCenter) {
  LegacyStrategySolver solver;
  std::string error;
  ASSERT_TRUE(solver.LoadTemplate(TemplatePath(), &error)) << error;

  StrategyConfig strategy_config = StableStrategyConfig();
  std::array<int, 7> counts{};
  counts.fill(5);
  std::vector<PlacementStep> placements;
  ASSERT_TRUE(solver.Solve(counts, strategy_config, &placements, &error))
      << error;

  ExpectZShapePlacementsUseCenter(placements);
  ExpectBrownPlacementsUseCenter(placements);
}

TEST(ZShapeReferencePointsTest, AdvancedStrategyPlacesGreenAndBlueAtCenter) {
  LegacyStrategySolver solver;
  std::string error;
  ASSERT_TRUE(solver.LoadTemplate(TemplatePath(), &error)) << error;

  StrategyConfig strategy_config = StableStrategyConfig();
  std::array<int, 7> counts{};
  counts[static_cast<size_t>(PieceColorToIndex(PieceColor::GREEN))] = 1;
  counts[static_cast<size_t>(PieceColorToIndex(PieceColor::BLUE))] = 1;
  std::vector<PlacementStep> placements;
  ASSERT_TRUE(solver.SolveAdvanced(
      counts, {PieceColor::GREEN, PieceColor::BLUE}, strategy_config,
      &placements, &error))
      << error;

  ExpectZShapePlacementsUseCenter(placements);
}

TEST(ZShapeReferencePointsTest, AdvancedStrategyPlacesBrownAtCenter) {
  LegacyStrategySolver solver;
  std::string error;
  ASSERT_TRUE(solver.LoadTemplate(TemplatePath(), &error)) << error;

  StrategyConfig strategy_config = StableStrategyConfig();
  std::array<int, 7> counts{};
  counts[static_cast<size_t>(PieceColorToIndex(PieceColor::BROWN))] = 2;
  std::vector<PlacementStep> placements;
  ASSERT_TRUE(solver.SolveAdvanced(counts, {PieceColor::BROWN},
                                   strategy_config, &placements, &error))
      << error;

  ExpectBrownPlacementsUseCenter(placements);
}

TEST(ZShapeReferencePointsTest, BrownKeepsNoYawEquivalenceByDefault) {
  EXPECT_DOUBLE_EQ(YawContinuityConfig().brown_equivalence_deg, 0.0);
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
