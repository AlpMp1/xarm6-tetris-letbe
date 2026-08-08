#include <limits>
#include <string>

#include <gtest/gtest.h>

#include "letbe/tray_grid_mvp.h"
#include "letbe/vision_pipeline.h"

namespace letbe {
namespace {

PlanarTransform2D Affine(double a, double b, double c,
                         double d, double e, double f) {
  PlanarTransform2D transform;
  transform.type = PlanarTransformType::kAffine;
  transform.coefficients = {a, b, c, d, e, f, 0.0, 0.0, 1.0};
  return transform;
}

calibration::TrayGridResult ValidTrayGrid() {
  calibration::TrayGridResult tray;
  tray.ok = true;
  tray.status = "OK";
  tray.columns = 10;
  tray.rows = 14;
  tray.grid_to_pixel = cv::Matx33d(
      10.0, 0.0, 100.0,
      0.0, -20.0, 500.0,
      0.0, 0.0, 1.0);
  return tray;
}

TEST(VisualTrayPlacementTest, StaticModeUsesOnlyPlaceTransform) {
  AppConfig config;
  config.execution.use_visual_tray = false;
  config.calibration.place_transform = Affine(2.0, 0.0, 10.0,
                                               0.0, 3.0, 20.0);
  config.calibration.pick_transform = Affine(1.0, 0.0, 1000.0,
                                              0.0, 1.0, 1000.0);

  cv::Point2d place_mm;
  cv::Point2d tray_pixel;
  std::string error;
  EXPECT_TRUE(ResolvePlaceRobotPoint(config, nullptr, cv::Point2d(6.5, 4.5),
                                     &place_mm, &tray_pixel, &error));
  EXPECT_DOUBLE_EQ(place_mm.x, 23.0);
  EXPECT_DOUBLE_EQ(place_mm.y, 33.5);
  EXPECT_TRUE(error.empty());
}

TEST(VisualTrayPlacementTest, VisualModeSwapsBoardAxesAndSupportsHalfGrid) {
  AppConfig config;
  config.execution.use_visual_tray = true;
  config.calibration.place_transform = Affine(0.0, 0.0, 9999.0,
                                               0.0, 0.0, 9999.0);
  config.calibration.pick_transform = Affine(1.0, 0.0, 1.0,
                                              0.0, 1.0, 2.0);
  const calibration::TrayGridResult tray = ValidTrayGrid();

  cv::Point2d place_mm;
  cv::Point2d tray_pixel;
  std::string error;
  ASSERT_TRUE(ResolvePlaceRobotPoint(config, &tray, cv::Point2d(6.5, 4.5),
                                     &place_mm, &tray_pixel, &error));
  EXPECT_DOUBLE_EQ(tray_pixel.x, 145.0);
  EXPECT_DOUBLE_EQ(tray_pixel.y, 370.0);
  EXPECT_DOUBLE_EQ(place_mm.x, 146.0);
  EXPECT_DOUBLE_EQ(place_mm.y, 372.0);
  EXPECT_TRUE(error.empty());
}

TEST(VisualTrayPlacementTest, VisualModeRejectsMissingOrFailedGridWithoutFallback) {
  AppConfig config;
  config.execution.use_visual_tray = true;
  config.calibration.place_transform = Affine(0.0, 0.0, 123.0,
                                               0.0, 0.0, 456.0);
  cv::Point2d place_mm;
  cv::Point2d tray_pixel;
  std::string error;

  EXPECT_FALSE(ResolvePlaceRobotPoint(config, nullptr, cv::Point2d(1.0, 2.0),
                                      &place_mm, &tray_pixel, &error));
  EXPECT_NE(error.find("visual tray"), std::string::npos);

  calibration::TrayGridResult failed;
  failed.ok = false;
  failed.status = "GRID_INCOMPLETE";
  error.clear();
  EXPECT_FALSE(ResolvePlaceRobotPoint(config, &failed, cv::Point2d(1.0, 2.0),
                                      &place_mm, &tray_pixel, &error));
  EXPECT_NE(error.find("GRID_INCOMPLETE"), std::string::npos);
}

TEST(VisualTrayPlacementTest, VisualModeRejectsNonFiniteRobotPoint) {
  AppConfig config;
  config.execution.use_visual_tray = true;
  config.calibration.pick_transform = Affine(
      1.0, 0.0, std::numeric_limits<double>::quiet_NaN(),
      0.0, 1.0, 0.0);
  const calibration::TrayGridResult tray = ValidTrayGrid();
  cv::Point2d place_mm;
  cv::Point2d tray_pixel;
  std::string error;

  EXPECT_FALSE(ResolvePlaceRobotPoint(config, &tray, cv::Point2d(1.0, 2.0),
                                      &place_mm, &tray_pixel, &error));
  EXPECT_NE(error.find("non-finite"), std::string::npos);
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
