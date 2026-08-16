#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "letbe/tray_grid_mvp.h"

namespace letbe {
namespace calibration {
namespace {

TEST(ManualTrayCornersTest, BuildsFullGridFromFourCorners) {
  // A 10x14 tray as a perfect axis-aligned grid: corners at known pixels.
  const int columns = 10;
  const int rows = 14;
  const float x0 = 100.0f;
  const float y0 = 100.0f;
  const float dx = 30.0f;  // column spacing px
  const float dy = 25.0f;  // row spacing px
  const cv::Point2f tl(x0, y0);
  const cv::Point2f tr(x0 + (columns - 1) * dx, y0);
  const cv::Point2f bl(x0, y0 + (rows - 1) * dy);
  const cv::Point2f br(x0 + (columns - 1) * dx, y0 + (rows - 1) * dy);

  std::string error;
  const TrayGridResult result =
      BuildTrayGridFromCorners(tl, tr, bl, br, columns, rows, &error);
  ASSERT_TRUE(result.ok) << result.status << ": " << error;
  EXPECT_EQ(result.status, "OK_MANUAL_CORNERS");
  EXPECT_EQ(result.columns, columns);
  EXPECT_EQ(result.rows, rows);
  EXPECT_EQ(static_cast<int>(result.points.size()), columns * rows);

  // Corners must map exactly to the given pixels.  Grid convention:
  //   TL -> (columns-1, rows-1)  TR -> (0, rows-1)
  //   BL -> (columns-1, 0)       BR -> (0, 0)
  cv::Point2d pixel;
  ASSERT_TRUE(MapTrayGridPoint(result, columns - 1, rows - 1, &pixel, &error))
      << error;
  EXPECT_NEAR(pixel.x, x0, 1e-3);  // TL top-left
  EXPECT_NEAR(pixel.y, y0, 1e-3);
  ASSERT_TRUE(MapTrayGridPoint(result, 0, rows - 1, &pixel, &error)) << error;
  EXPECT_NEAR(pixel.x, x0 + (columns - 1) * dx, 1e-3);  // TR top-right
  EXPECT_NEAR(pixel.y, y0, 1e-3);
  ASSERT_TRUE(MapTrayGridPoint(result, columns - 1, 0, &pixel, &error))
      << error;
  EXPECT_NEAR(pixel.x, x0, 1e-3);  // BL bottom-left
  EXPECT_NEAR(pixel.y, y0 + (rows - 1) * dy, 1e-3);
  ASSERT_TRUE(MapTrayGridPoint(result, 0, 0, &pixel, &error)) << error;
  EXPECT_NEAR(pixel.x, x0 + (columns - 1) * dx, 1e-3);  // BR bottom-right
  EXPECT_NEAR(pixel.y, y0 + (rows - 1) * dy, 1e-3);
}

TEST(ManualTrayCornersTest, RejectsNonFiniteCorner) {
  const cv::Point2f tl(100.0f, 100.0f);
  const cv::Point2f tr(400.0f, 100.0f);
  const cv::Point2f bl(100.0f, 400.0f);
  const cv::Point2f br(std::numeric_limits<float>::quiet_NaN(), 400.0f);
  std::string error;
  const TrayGridResult result =
      BuildTrayGridFromCorners(tl, tr, bl, br, 10, 14, &error);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, "INVALID_CORNER");
}

TEST(ManualTrayCornersTest, RejectsInvalidGridSize) {
  std::string error;
  const TrayGridResult result = BuildTrayGridFromCorners(
      cv::Point2f(0, 0), cv::Point2f(1, 0), cv::Point2f(0, 1), cv::Point2f(1, 1),
      1, 14, &error);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, "INVALID_GRID_SIZE");
}

TEST(ManualTrayCornersTest, InteriorPointInterpolatesBetweenCorners) {
  // Center point (5, 7) of a 10x14 grid should land at the bilinear position.
  const int columns = 10;
  const int rows = 14;
  const float x0 = 100.0f;
  const float y0 = 100.0f;
  const float dx = 30.0f;
  const float dy = 25.0f;
  std::string error;
  const TrayGridResult result = BuildTrayGridFromCorners(
      cv::Point2f(x0, y0), cv::Point2f(x0 + 9 * dx, y0),
      cv::Point2f(x0, y0 + 13 * dy), cv::Point2f(x0 + 9 * dx, y0 + 13 * dy),
      columns, rows, &error);
  ASSERT_TRUE(result.ok);
  cv::Point2d pixel;
  ASSERT_TRUE(MapTrayGridPoint(result, 5, 7, &pixel, &error)) << error;
  // grid_x=5 -> 4 columns left of the right edge; grid_y=7 -> 6 rows up from
  // the bottom (since grid_x=0 is rightmost and grid_y=0 is bottommost).
  EXPECT_NEAR(pixel.x, x0 + 4 * dx, 1e-3);
  EXPECT_NEAR(pixel.y, y0 + 6 * dy, 1e-3);
}

}  // namespace
}  // namespace calibration
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
