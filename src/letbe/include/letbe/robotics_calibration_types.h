#pragma once

// Robotics-calibration shared pose/rigid-transform types.
//
// This experimental module is deliberately isolated from the production
// pick_transform / place_transform path.  It uses plain OpenCV cv::Mat (4x4
// homogeneous transforms in CV_64F) so every stage -- circle-grid detection,
// hand-eye, TCP, work-plane and pixel-to-base projection -- stays readable,
// testable and free of ROS dependencies.
//
// Coordinate convention (right-handed, column-vector transforms):
//   T_AB  means "pose of frame B expressed in frame A".
//   p_A = T_AB * p_B
// Compose: T_AC = T_AB * T_BC.
//
// Frames used across this module:
//   B : robot base
//   F : robot flange
//   T : tool / suction TCP
//   C : camera (optical frame, z forward)
//   G : calibration grid (circle board, z=0 plane)
//   W : work plane
//   P : image pixel

#include <array>
#include <string>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

namespace letbe {
namespace robotics_calibration {

// 4x4 homogeneous transform, CV_64F.  Defaults to identity.
using Pose = cv::Mat;

inline Pose MakeIdentityPose() {
  return cv::Mat::eye(4, 4, CV_64F);
}

// Build T from a 3x3 rotation R and 3x1 translation t.
inline Pose PoseFromRotationTranslation(const cv::Mat& rotation,
                                        const cv::Mat& translation) {
  Pose pose = cv::Mat::eye(4, 4, CV_64F);
  rotation.copyTo(pose(cv::Rect(0, 0, 3, 3)));
  translation.copyTo(pose(cv::Rect(3, 0, 1, 3)));
  return pose;
}

inline cv::Mat RotationPart(const Pose& pose) {
  return pose(cv::Rect(0, 0, 3, 3)).clone();
}

inline cv::Mat TranslationPart(const Pose& pose) {
  return pose(cv::Rect(3, 0, 1, 3)).clone();
}

// Rodrigues rotation-vector <-> 3x3 rotation matrix.
inline cv::Mat RotationFromRvec(const cv::Mat& rvec) {
  cv::Mat rotation;
  cv::Rodrigues(rvec, rotation);
  return rotation;
}

inline cv::Mat RvecFromRotation(const cv::Mat& rotation) {
  cv::Mat rvec;
  cv::Rodrigues(rotation, rvec);
  return rvec;
}

// Fixed-axis RPY (radians) <-> rotation matrix.  R = Rz(yaw) * Ry(pitch) * Rx(roll).
cv::Mat RotationFromRpy(double roll, double pitch, double yaw);
std::array<double, 3> RpyFromRotation(const cv::Mat& rotation);

// Pose of the same transform inverted: inv(T_AB) = T_BA.
Pose InvertPose(const Pose& pose);

// Compose two transforms: returns T_AC = T_AB * T_BC.
Pose ComposePose(const Pose& a_to_b, const Pose& b_to_c);

// Camera intrinsics: 3x3 K (CV_64F) plus distortion coefficients.  For a
// rectified image the distortion coefficients must be treated as zero even if
// the raw camera_info reports non-zero values.
struct CameraIntrinsics {
  cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
  cv::Mat distortion = cv::Mat::zeros(5, 1, CV_64F);
};

// Full board pose estimate from a single PnP solve.
struct BoardPoseEstimate {
  bool ok = false;
  Pose camera_T_grid = MakeIdentityPose();
  cv::Mat rvec;
  cv::Mat tvec;
  double reprojection_error_px = 0.0;
  int point_count = 0;
  std::string status;
};

// Solve board pose C_T_G from image points, object points and intrinsics.
// Uses solvePnP with an iterative refinement and zero distortion when the
// caller signals a rectified image.
BoardPoseEstimate SolveBoardPose(const std::vector<cv::Point3f>& object_points,
                                 const std::vector<cv::Point2f>& image_points,
                                 const CameraIntrinsics& intrinsics,
                                 bool rectified_image);

}  // namespace robotics_calibration
}  // namespace letbe
