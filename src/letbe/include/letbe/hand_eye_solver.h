#pragma once

// Hand-eye calibration solver (stage 4).
//
// Given multiple pairs of
//   - B_T_F : robot base <- flange (gripper2base in OpenCV terminology)
//   - C_T_G : camera  <- grid   (target2cam  in OpenCV terminology)
// the solver estimates the fixed camera-on-flange transform F_T_C.
//
// Coordinate mapping to OpenCV's cv::calibrateHandEye:
//   R_gripper2base = R(B_T_F),  t_gripper2base = t(B_T_F)
//   R_target2cam   = R(C_T_G),  t_target2cam   = t(C_T_G)
//   R_cam2gripper  = R(F_T_C),  t_cam2gripper  = t(F_T_C)
// i.e. the OpenCV output cam2gripper IS the desired F_T_C directly.

#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>

#include "letbe/robotics_calibration_types.h"

namespace letbe {
namespace robotics_calibration {

struct HandEyeResult {
  bool ok = false;
  Pose flange_T_camera = MakeIdentityPose();
  // Per-method results so the operator can compare Tsai/Park/Horaud/Daniilidis.
  std::vector<HandEyeResult> all_methods;
  int sample_count = 0;
  int method = static_cast<int>(cv::CALIB_HAND_EYE_TSAI);
  std::string status;
};

// Solve hand-eye from N sample pose pairs.  Uses cv::calibrateHandEye with the
// requested method and returns the flange_T_camera transform plus all-method
// variants for comparison.
HandEyeResult SolveHandEye(
    const std::vector<Pose>& base_T_flange,
    const std::vector<Pose>& camera_T_grid,
    cv::HandEyeCalibrationMethod method = cv::CALIB_HAND_EYE_TSAI);

// Build synthetic hand-eye data for tests: a known F_T_C and a fixed B_T_G,
// then random B_T_F -> derive C_T_G -> recover F_T_C.
struct SyntheticHandEyeData {
  Pose flange_T_camera;
  Pose base_T_grid;
  std::vector<Pose> base_T_flange;
  std::vector<Pose> camera_T_grid;
};

SyntheticHandEyeData GenerateSyntheticHandEyeData(int sample_count,
                                                  double translation_scale_mm);

}  // namespace robotics_calibration
}  // namespace letbe
