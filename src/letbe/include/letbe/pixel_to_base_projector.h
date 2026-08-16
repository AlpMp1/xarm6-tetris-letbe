#pragma once

// Pixel -> robot base projector (stage 7).
//
// Given a pixel, camera intrinsics, the current B_T_F, hand-eye F_T_C and the
// work plane in base, compute where the camera ray through that pixel
// intersects the work plane, expressed in the robot base frame.
//
//   ray_C        = inverse(K) * [u, v, 1]
//   B_T_C        = B_T_F * F_T_C
//   ray_B_origin = t(B_T_C)
//   ray_B_dir    = R(B_T_C) * ray_C
//   intersect ray_B with plane n . X + d = 0

#include <string>

#include <opencv2/core.hpp>

#include "letbe/robotics_calibration_types.h"
#include "letbe/workplane_calibration.h"

namespace letbe {
namespace robotics_calibration {

struct PixelToBaseResult {
  bool ok = false;
  cv::Mat base_point = cv::Mat::zeros(3, 1, CV_64F);  // B_p
  std::string status;
};

// Project a single pixel (u, v) onto the work plane.
PixelToBaseResult ProjectPixelToBase(const cv::Point2d& pixel,
                                     const CameraIntrinsics& intrinsics,
                                     const Pose& base_T_flange,
                                     const Pose& flange_T_camera,
                                     const WorkPlane& plane);

}  // namespace robotics_calibration
}  // namespace letbe
