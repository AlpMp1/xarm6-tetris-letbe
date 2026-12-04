#include "letbe/robotics_calibration_types.h"

#include <cmath>

namespace letbe {
namespace robotics_calibration {

cv::Mat RotationFromRpy(double roll, double pitch, double yaw) {
  const double cr = std::cos(roll);
  const double sr = std::sin(roll);
  const double cp = std::cos(pitch);
  const double sp = std::sin(pitch);
  const double cy = std::cos(yaw);
  const double sy = std::sin(yaw);

  // R = Rz(yaw) * Ry(pitch) * Rx(roll)
  cv::Mat R = cv::Mat::eye(3, 3, CV_64F);
  R.at<double>(0, 0) = cy * cp;
  R.at<double>(0, 1) = cy * sp * sr - sy * cr;
  R.at<double>(0, 2) = cy * sp * cr + sy * sr;
  R.at<double>(1, 0) = sy * cp;
  R.at<double>(1, 1) = sy * sp * sr + cy * cr;
  R.at<double>(1, 2) = sy * sp * cr - cy * sr;
  R.at<double>(2, 0) = -sp;
  R.at<double>(2, 1) = cp * sr;
  R.at<double>(2, 2) = cp * cr;
  return R;
}

std::array<double, 3> RpyFromRotation(const cv::Mat& rotation) {
  const double r00 = rotation.at<double>(0, 0);
  const double r10 = rotation.at<double>(1, 0);
  const double r20 = rotation.at<double>(2, 0);
  const double r21 = rotation.at<double>(2, 1);
  const double r22 = rotation.at<double>(2, 2);

  const double pitch = std::atan2(-r20, std::hypot(r00, r10));
  double roll = 0.0;
  double yaw = 0.0;
  if (std::abs(std::cos(pitch)) > 1e-9) {
    roll = std::atan2(r21, r22);
    yaw = std::atan2(r10, r00);
  } else {
    // Gimbal lock: fold all rotation into yaw.
    roll = 0.0;
    yaw = std::atan2(-r00 * rotation.at<double>(0, 1), r10);
  }
  return {roll, pitch, yaw};
}

Pose InvertPose(const Pose& pose) {
  cv::Mat R = RotationPart(pose);
  cv::Mat t = TranslationPart(pose);
  cv::Mat R_t = R.t();
  cv::Mat inv_t = -R_t * t;
  return PoseFromRotationTranslation(R_t, inv_t);
}

Pose ComposePose(const Pose& a_to_b, const Pose& b_to_c) {
  return a_to_b * b_to_c;
}

BoardPoseEstimate SolveBoardPose(const std::vector<cv::Point3f>& object_points,
                                 const std::vector<cv::Point2f>& image_points,
                                 const CameraIntrinsics& intrinsics,
                                 bool rectified_image) {
  BoardPoseEstimate estimate;
  if (object_points.size() != image_points.size() ||
      object_points.size() < 4) {
    estimate.status = "POINT_MISMATCH";
    return estimate;
  }
  if (intrinsics.K.rows != 3 || intrinsics.K.cols != 3) {
    estimate.status = "INVALID_K";
    return estimate;
  }

  cv::Mat distortion = cv::Mat::zeros(5, 1, CV_64F);
  if (!rectified_image) {
    distortion = intrinsics.distortion;
  }

  cv::Mat rvec;
  cv::Mat tvec;
  const bool solved = cv::solvePnP(object_points, image_points, intrinsics.K,
                                   distortion, rvec, tvec, false,
                                   cv::SOLVEPNP_ITERATIVE);
  if (!solved) {
    estimate.status = "PNP_FAILED";
    return estimate;
  }

  estimate.rvec = rvec;
  estimate.tvec = tvec;
  estimate.camera_T_grid = PoseFromRotationTranslation(
      RotationFromRvec(rvec), tvec);
  estimate.ok = true;
  estimate.point_count = static_cast<int>(image_points.size());
  estimate.status = "OK";

  // Reprojection error (mean pixel distance).
  std::vector<cv::Point2f> projected;
  cv::projectPoints(object_points, rvec, tvec, intrinsics.K, distortion,
                    projected);
  double sum_sq = 0.0;
  for (size_t i = 0; i < image_points.size(); ++i) {
    const double dx = image_points[i].x - projected[i].x;
    const double dy = image_points[i].y - projected[i].y;
    sum_sq += dx * dx + dy * dy;
  }
  estimate.reprojection_error_px =
      std::sqrt(sum_sq / static_cast<double>(image_points.size()));
  return estimate;
}

}  // namespace robotics_calibration
}  // namespace letbe
