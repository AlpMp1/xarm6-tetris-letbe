#pragma once

// Hand-eye calibration sample dataset format (stage 3).
//
// Each sample records one camera frame + robot pose pair, plus the board pose
// recovered from that frame by solvePnP.  It does NOT move the robot: the
// operator moves the robot to a pose, then records a sample.  This keeps the
// experimental module fully isolated from the production execution path.

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "letbe/robotics_calibration_types.h"

namespace letbe {
namespace robotics_calibration {

struct HandEyeSample {
  int sample_id = 0;
  double timestamp_sec = 0.0;
  std::string image_path;
  std::string debug_image_path;

  CameraIntrinsics camera_info;

  // Robot base <- flange pose B_T_F.
  Pose base_T_flange = MakeIdentityPose();
  // Camera <- grid pose C_T_G (from solvePnP).
  Pose camera_T_grid = MakeIdentityPose();

  int detected_points = 0;
  double reprojection_error_px = 0.0;
};

struct HandEyeDataset {
  std::vector<HandEyeSample> samples;
};

// Append a sample and return its sample_id (1-based).
int AppendSample(HandEyeDataset* dataset, const HandEyeSample& sample);

// Serialize the dataset to JSON and write it to `path`.  Returns true on
// success and writes a human-readable error into `*error` otherwise.
bool SaveHandEyeDataset(const std::string& path,
                        const HandEyeDataset& dataset,
                        std::string* error);

// Load a dataset JSON from `path`.
bool LoadHandEyeDataset(const std::string& path,
                        HandEyeDataset* dataset,
                        std::string* error);

// Minimum sample count required for a stable hand-eye solve.
inline constexpr int kMinHandEyeSamples = 4;

}  // namespace robotics_calibration
}  // namespace letbe
