#include <gtest/gtest.h>

#include <cmath>

#include "letbe/pixel_to_base_projector.h"
#include "letbe/robotics_calibration_types.h"
#include "letbe/workplane_calibration.h"

namespace letbe {
namespace robotics_calibration {
namespace {

TEST(PixelToBaseProjectorTest, RoundTripsThroughKnownPoint) {
  // A known 3D point on the work plane, projected to a pixel, then back to the
  // plane; the recovered base point must match the original.  The camera looks
  // straight down (roll = pi) so the point below it lies in front of the lens.
  CameraIntrinsics intrinsics;
  intrinsics.K = (cv::Mat_<double>(3, 3) << 900, 0, 640, 0, 900, 360, 0, 0, 1);

  const Pose base_T_flange = PoseFromRotationTranslation(
      RotationFromRpy(0.0, 0.0, 0.0),
      (cv::Mat_<double>(3, 1) << 300, 200, 400));
  const Pose flange_T_camera = PoseFromRotationTranslation(
      RotationFromRpy(CV_PI, 0.0, 0.0),
      (cv::Mat_<double>(3, 1) << 30, -20, 55));
  const Pose base_T_camera = ComposePose(base_T_flange, flange_T_camera);
  const Pose camera_T_base = InvertPose(base_T_camera);

  // Work plane z = 0 in base.
  WorkPlane plane;
  plane.normal = (cv::Mat_<double>(3, 1) << 0, 0, 1);
  plane.d = 0.0;

  // Known base point on the plane, directly below the camera.
  const cv::Mat base_point =
      (cv::Mat_<double>(3, 1) << 320.0, 185.0, 0.0);

  // Project base point into camera then to pixel.
  // p_cam = camera_T_base * [base_point; 1], then (x/z, y/z).
  const cv::Mat base_h = (cv::Mat_<double>(4, 1) << base_point.at<double>(0),
                          base_point.at<double>(1), base_point.at<double>(2),
                          1.0);
  const cv::Mat cam_h = camera_T_base * base_h;
  const double cx = cam_h.at<double>(0) / cam_h.at<double>(2);
  const double cy = cam_h.at<double>(1) / cam_h.at<double>(2);
  const cv::Mat pixel_h = intrinsics.K *
                          (cv::Mat_<double>(3, 1) << cx, cy, 1.0);
  const cv::Point2d pixel(pixel_h.at<double>(0) / pixel_h.at<double>(2),
                          pixel_h.at<double>(1) / pixel_h.at<double>(2));

  const PixelToBaseResult result =
      ProjectPixelToBase(pixel, intrinsics, base_T_flange, flange_T_camera,
                         plane);
  ASSERT_TRUE(result.ok) << result.status;
  EXPECT_NEAR(result.base_point.at<double>(0), base_point.at<double>(0), 1e-6);
  EXPECT_NEAR(result.base_point.at<double>(1), base_point.at<double>(1), 1e-6);
  EXPECT_NEAR(result.base_point.at<double>(2), base_point.at<double>(2), 1e-6);
}

TEST(PixelToBaseProjectorTest, RayParallelToPlaneFails) {
  CameraIntrinsics intrinsics;
  intrinsics.K = (cv::Mat_<double>(3, 3) << 900, 0, 640, 0, 900, 360, 0, 0, 1);
  const Pose base_T_flange = MakeIdentityPose();
  const Pose flange_T_camera = MakeIdentityPose();
  // Plane whose normal is perpendicular to the z-axis camera ray for a centre
  // pixel: use a vertical plane x = 0 with a ray along z.
  WorkPlane plane;
  plane.normal = (cv::Mat_<double>(3, 1) << 1, 0, 0);
  plane.d = 0.0;
  // Centre pixel ray is along +z, parallel to a vertical plane.
  const PixelToBaseResult result =
      ProjectPixelToBase(cv::Point2d(640, 360), intrinsics, base_T_flange,
                         flange_T_camera, plane);
  EXPECT_FALSE(result.ok);
}

}  // namespace
}  // namespace robotics_calibration
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
