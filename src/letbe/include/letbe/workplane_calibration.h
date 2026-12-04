#pragma once

// Work-plane calibration (stage 6).
//
// The work plane is the physical surface where blocks are picked/placed.  Two
// input modes are supported:
//   A: robot TCP touches several points on the plane -> fit n . X + d = 0.
//   B: circle board lies flat on the plane; given B_T_F, F_T_C and C_T_G we
//      derive B_T_G and take the board's z=0 plane as the work plane.

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "letbe/robotics_calibration_types.h"

namespace letbe {
namespace robotics_calibration {

// A plane expressed as unit normal n and signed offset d such that n . X + d = 0.
struct WorkPlane {
  cv::Mat normal = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 1.0);
  double d = 0.0;
};

struct WorkPlaneResult {
  bool ok = false;
  WorkPlane plane;
  double residual_mm = 0.0;
  double max_residual_mm = 0.0;
  int sample_count = 0;
  std::string status;
};

// Mode A: fit a plane to several base points.
WorkPlaneResult FitPlaneFromPoints(const std::vector<cv::Mat>& base_points);

// Mode B: derive the work plane from a circle board lying flat on it.
//   base_T_grid = base_T_flange * flange_T_camera * camera_T_grid
//   The board z=0 plane becomes the work plane.
WorkPlaneResult PlaneFromBoard(const Pose& base_T_flange,
                               const Pose& flange_T_camera,
                               const Pose& camera_T_grid);

}  // namespace robotics_calibration
}  // namespace letbe
