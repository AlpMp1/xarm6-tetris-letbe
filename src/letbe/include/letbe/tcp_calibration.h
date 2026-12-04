#pragma once

// TCP calibration (stage 5).
//
// The suction TCP F_p_T is the fixed tool offset expressed in the flange frame.
// The operator moves the robot so the suction centre touches the SAME fixed
// world point B_p_fixed at several orientations; the flange poses B_T_F_i are
// recorded.  Each sample satisfies:
//
//   B_R_F_i * F_p_T + B_t_F_i = B_p_fixed
//
// which is a linear least-squares system in the unknowns F_p_T and B_p_fixed.

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "letbe/robotics_calibration_types.h"

namespace letbe {
namespace robotics_calibration {

struct TcpCalibrationResult {
  bool ok = false;
  cv::Mat flange_p_tcp = cv::Mat::zeros(3, 1, CV_64F);  // F_p_T
  cv::Mat base_p_fixed = cv::Mat::zeros(3, 1, CV_64F);  // B_p_fixed
  double residual_mm = 0.0;                              // mean residual
  double max_residual_mm = 0.0;
  int sample_count = 0;
  std::string status;
};

// Solve TCP offset from flange poses recorded while touching one fixed point.
// Requires at least 4 samples with varied orientations.
TcpCalibrationResult SolveTcpCalibration(
    const std::vector<Pose>& base_T_flange);

// Build synthetic TCP samples from a known F_p_T and B_p_fixed.
std::vector<Pose> GenerateSyntheticTcpPoses(const cv::Mat& flange_p_tcp,
                                            const cv::Mat& base_p_fixed,
                                            int sample_count);

}  // namespace robotics_calibration
}  // namespace letbe
