#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "letbe/circle_center_mvp.h"

namespace letbe {
namespace calibration {

struct CirclePickExtractionResult {
  bool ok = false;
  std::string status = "NO_TRIPLET";
  std::string label;
  std::string next_label;
  cv::Point2d center;
  std::size_t representative_index = 0;
  int valid_frames = 0;
  double center_mad_px = 0.0;
  double center_max_error_px = 0.0;
  double midpoint_error_px = 0.0;
  cv::Mat representative_frame;
  cv::Mat debug_image;
  cv::Mat mask;
};

std::optional<std::string> NextCalibrationLabel(const std::string& label);

CirclePickExtractionResult ExtractCirclePickPoint(
    const std::vector<cv::Mat>& frames,
    const std::string& label,
    const CircleMvpOptions& options = CircleMvpOptions{});

}  // namespace calibration
}  // namespace letbe
