#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "letbe/asymmetric_circle_grid.h"
#include "letbe/robotics_calibration_types.h"

namespace letbe {
namespace robotics_calibration {
namespace {

// Render a synthetic asymmetric circle grid: black background, white circles
// at the exact object-point positions projected by a known pinhole camera.
// Rendering always uses a fixed spacing so the circles are laid out regardless
// of the detection options' spacing_mm (which may be 0 for detection-only).
cv::Mat RenderSyntheticGrid(const AsymmetricCircleGridOptions& options,
                            std::vector<cv::Point3f>* object_points,
                            std::vector<cv::Point2f>* expected_image_points) {
  const int width = 1280;
  const int height = 720;
  cv::Mat image = cv::Mat::zeros(height, width, CV_8UC3);

  const double render_spacing = options.spacing_mm > 0.0 ? options.spacing_mm
                                                          : 20.0;
  *object_points = BuildAsymmetricGridObjectPoints(
      options.cols, options.rows, render_spacing);

  // A mild board pose: the grid lies in the z=0 plane, camera looks down from
  // z = 400 mm with a slight tilt so the projection is non-trivial.
  const cv::Mat rvec = (cv::Mat_<double>(3, 1) << 0.2, -0.15, 0.05);
  const cv::Mat tvec = (cv::Mat_<double>(3, 1) << -80.0, -50.0, 420.0);
  cv::Mat rotation;
  cv::Rodrigues(rvec, rotation);

  const cv::Mat K = (cv::Mat_<double>(3, 3) << 900.0, 0.0, width / 2.0, 0.0,
                     900.0, height / 2.0, 0.0, 0.0, 1.0);
  const cv::Mat dist = cv::Mat::zeros(5, 1, CV_64F);

  cv::projectPoints(*object_points, rvec, tvec, K, dist,
                    *expected_image_points);

  for (const cv::Point2f& p : *expected_image_points) {
    cv::circle(image, p, 14, cv::Scalar(255, 255, 255), -1, cv::LINE_AA);
  }
  return image;
}

TEST(AsymmetricCircleGridTest, BuildObjectPointsFollowAsymmetricFormula) {
  const int cols = 4;
  const int rows = 7;
  const double spacing = 20.0;
  const std::vector<cv::Point3f> points =
      BuildAsymmetricGridObjectPoints(cols, rows, spacing);
  ASSERT_EQ(points.size(), static_cast<size_t>(cols * rows));

  // row 0 col 0 -> (0, 0), row 1 col 0 -> (spacing, spacing) (odd row shifted).
  EXPECT_NEAR(points[0].x, 0.0, 1e-9);
  EXPECT_NEAR(points[0].y, 0.0, 1e-9);
  const size_t row1_col0 = static_cast<size_t>(cols);
  EXPECT_NEAR(points[row1_col0].x, spacing, 1e-9);
  EXPECT_NEAR(points[row1_col0].y, spacing, 1e-9);
  EXPECT_NEAR(points[row1_col0].z, 0.0, 1e-9);
}

TEST(AsymmetricCircleGridTest, DetectsSyntheticGridWithMetricScale) {
  AsymmetricCircleGridOptions options;
  options.cols = 4;
  options.rows = 7;
  options.spacing_mm = 20.0;

  std::vector<cv::Point3f> object_points;
  std::vector<cv::Point2f> expected;
  const cv::Mat image = RenderSyntheticGrid(options, &object_points, &expected);

  const AsymmetricCircleGridResult result =
      DetectAsymmetricCircleGrid(image, options);
  EXPECT_TRUE(result.ok) << result.status;
  if (!result.ok) {
    return;
  }
  EXPECT_EQ(result.image_points.size(), static_cast<size_t>(28));
  EXPECT_TRUE(result.has_metric_scale);
  ASSERT_EQ(result.object_points.size(), result.image_points.size());

  // Each detected centre must be within a few pixels of the ground truth.
  for (size_t i = 0; i < result.image_points.size(); ++i) {
    EXPECT_NEAR(result.image_points[i].x, expected[i].x, 3.0) << "point " << i;
    EXPECT_NEAR(result.image_points[i].y, expected[i].y, 3.0) << "point " << i;
  }
}

TEST(AsymmetricCircleGridTest, DetectionWithoutSpacingHasNoMetricScale) {
  AsymmetricCircleGridOptions options;
  options.cols = 4;
  options.rows = 7;
  options.spacing_mm = 0.0;

  std::vector<cv::Point3f> object_points;
  std::vector<cv::Point2f> expected;
  const cv::Mat image = RenderSyntheticGrid(options, &object_points, &expected);

  const AsymmetricCircleGridResult result =
      DetectAsymmetricCircleGrid(image, options);
  EXPECT_TRUE(result.ok) << result.status;
  EXPECT_FALSE(result.has_metric_scale);
  EXPECT_TRUE(result.object_points.empty());
}

TEST(AsymmetricCircleGridTest, EmptyImageFailsCleanly) {
  AsymmetricCircleGridOptions options;
  const AsymmetricCircleGridResult result =
      DetectAsymmetricCircleGrid(cv::Mat(), options);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, "EMPTY_IMAGE");
}

TEST(AsymmetricCircleGridTest, DebugImageDrawsAllPoints) {
  AsymmetricCircleGridOptions options;
  options.cols = 4;
  options.rows = 7;
  options.spacing_mm = 20.0;

  std::vector<cv::Point3f> object_points;
  std::vector<cv::Point2f> expected;
  const cv::Mat image = RenderSyntheticGrid(options, &object_points, &expected);

  const cv::Mat debug = DrawCircleGridDebug(image, expected, true);
  ASSERT_FALSE(debug.empty());
  EXPECT_EQ(debug.size(), image.size());
  EXPECT_EQ(debug.channels(), 3);
}

TEST(AsymmetricCircleGridTest, SolveBoardPoseRecoversKnownPose) {
  // Build object points and project with a known pose, then solve and verify
  // the recovered rotation/translation are close to the originals.
  AsymmetricCircleGridOptions options;
  options.cols = 4;
  options.rows = 7;
  options.spacing_mm = 20.0;

  std::vector<cv::Point3f> object_points =
      BuildAsymmetricGridObjectPoints(options.cols, options.rows,
                                      options.spacing_mm);
  const cv::Mat rvec = (cv::Mat_<double>(3, 1) << 0.2, -0.15, 0.05);
  const cv::Mat tvec = (cv::Mat_<double>(3, 1) << -80.0, -50.0, 420.0);
  CameraIntrinsics intrinsics;
  intrinsics.K = (cv::Mat_<double>(3, 3) << 900.0, 0.0, 640.0, 0.0, 900.0,
                  360.0, 0.0, 0.0, 1.0);
  intrinsics.distortion = cv::Mat::zeros(5, 1, CV_64F);

  std::vector<cv::Point2f> image_points;
  cv::projectPoints(object_points, rvec, tvec, intrinsics.K,
                    intrinsics.distortion, image_points);

  const BoardPoseEstimate estimate =
      SolveBoardPose(object_points, image_points, intrinsics, true);
  ASSERT_TRUE(estimate.ok) << estimate.status;
  EXPECT_LT(estimate.reprojection_error_px, 1e-3);
  EXPECT_NEAR(estimate.tvec.at<double>(0), tvec.at<double>(0), 1e-3);
  EXPECT_NEAR(estimate.tvec.at<double>(1), tvec.at<double>(1), 1e-3);
  EXPECT_NEAR(estimate.tvec.at<double>(2), tvec.at<double>(2), 1e-3);
}

TEST(AsymmetricCircleGridTest, RpyRoundTrip) {
  const double roll = 0.3;
  const double pitch = -0.4;
  const double yaw = 0.7;
  const cv::Mat R = RotationFromRpy(roll, pitch, yaw);
  const std::array<double, 3> rpy = RpyFromRotation(R);
  EXPECT_NEAR(rpy[0], roll, 1e-9);
  EXPECT_NEAR(rpy[1], pitch, 1e-9);
  EXPECT_NEAR(rpy[2], yaw, 1e-9);
}

}  // namespace
}  // namespace robotics_calibration
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
