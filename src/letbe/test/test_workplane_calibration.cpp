#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "letbe/robotics_calibration_types.h"
#include "letbe/workplane_calibration.h"

namespace letbe {
namespace robotics_calibration {
namespace {

TEST(WorkplaneCalibrationTest, FitsHorizontalPlaneExactly) {
  // Points on z = 100 plane.
  std::vector<cv::Mat> points;
  for (double x : {0.0, 100.0, 200.0, 50.0, 150.0}) {
    for (double y : {0.0, 100.0, 200.0}) {
      points.push_back((cv::Mat_<double>(3, 1) << x, y, 100.0));
    }
  }
  const WorkPlaneResult result = FitPlaneFromPoints(points);
  ASSERT_TRUE(result.ok) << result.status;
  // Normal should be (0,0,1), d = -100.
  EXPECT_NEAR(result.plane.normal.at<double>(0), 0.0, 1e-6);
  EXPECT_NEAR(result.plane.normal.at<double>(1), 0.0, 1e-6);
  EXPECT_NEAR(result.plane.normal.at<double>(2), 1.0, 1e-6);
  EXPECT_NEAR(result.plane.d, -100.0, 1e-6);
  EXPECT_LT(result.residual_mm, 1e-6);
}

TEST(WorkplaneCalibrationTest, FitsTiltedPlaneWithLowResidual) {
  // Tilted plane n . X + d = 0 with n = normalize(0.1, -0.2, 1.0).
  cv::Mat n = (cv::Mat_<double>(3, 1) << 0.1, -0.2, 1.0);
  n /= cv::norm(n);
  const double d = -50.0;

  std::mt19937 rng(7);
  std::uniform_real_distribution<double> dist(-80.0, 80.0);
  std::vector<cv::Mat> points;
  for (int i = 0; i < 20; ++i) {
    const double x = dist(rng);
    const double y = dist(rng);
    const double z = -(n.at<double>(0) * x + n.at<double>(1) * y + d) /
                     n.at<double>(2);
    points.push_back((cv::Mat_<double>(3, 1) << x, y, z));
  }

  const WorkPlaneResult result = FitPlaneFromPoints(points);
  ASSERT_TRUE(result.ok) << result.status;
  EXPECT_LT(result.residual_mm, 1e-6);
  // Recovered normal should match up to sign (we force +z component).
  EXPECT_NEAR(result.plane.normal.dot(n), 1.0, 1e-6);
}

TEST(WorkplaneCalibrationTest, RejectsTooFewPoints) {
  std::vector<cv::Mat> points = {(cv::Mat_<double>(3, 1) << 0, 0, 0),
                                 (cv::Mat_<double>(3, 1) << 1, 0, 0)};
  const WorkPlaneResult result = FitPlaneFromPoints(points);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, "INSUFFICIENT_POINTS");
}

TEST(WorkplaneCalibrationTest, PlaneFromBoardMatchesGridZPlane) {
  const Pose base_T_flange = PoseFromRotationTranslation(
      RotationFromRpy(0.1, -0.2, 0.05),
      (cv::Mat_<double>(3, 1) << 300, 200, 400));
  const Pose flange_T_camera = PoseFromRotationTranslation(
      RotationFromRpy(0.2, -0.35, 0.15),
      (cv::Mat_<double>(3, 1) << 30, -20, 55));
  const Pose camera_T_grid = PoseFromRotationTranslation(
      RotationFromRpy(0.3, -0.1, 0.0),
      (cv::Mat_<double>(3, 1) << -80, -50, 420));

  const WorkPlaneResult result =
      PlaneFromBoard(base_T_flange, flange_T_camera, camera_T_grid);
  ASSERT_TRUE(result.ok);

  // The grid origin (0,0,0) must lie exactly on the recovered plane.
  const Pose base_T_grid =
      ComposePose(base_T_flange,
                  ComposePose(flange_T_camera, camera_T_grid));
  const cv::Mat origin = TranslationPart(base_T_grid);
  EXPECT_NEAR(result.plane.normal.dot(origin) + result.plane.d, 0.0, 1e-9);
}

}  // namespace
}  // namespace robotics_calibration
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
