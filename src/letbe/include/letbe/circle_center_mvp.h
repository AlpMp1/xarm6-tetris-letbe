#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace letbe {
namespace calibration {

struct CircleMvpOptions {
  int frame_count = 15;
  int min_valid_frames = 12;
  double min_area_px = 20.0;
  double max_area_px = 250.0;
  double min_axis_ratio = 0.75;
  double max_size_error = 0.20;
  double max_line_error = 0.10;
  double max_spacing_error = 0.20;
  double max_midpoint_error_px = 1.0;
  double outlier_distance_px = 1.0;
  double max_center_mad_px = 0.35;
};

struct CircleFrameResult {
  bool ok = false;
  std::string status = "NO_TRIPLET";
  std::array<cv::RotatedRect, 3> holes{};
  cv::Point2d center;
  double midpoint_error_px = 0.0;
  cv::Mat mask;
};

struct CircleBatchResult {
  bool ok = false;
  std::string status = "INSUFFICIENT_VALID_FRAMES";
  cv::Point2d center;
  std::size_t representative_index = 0;
  int valid_frames = 0;
  double center_mad_px = 0.0;
  double center_max_error_px = 0.0;
};

CircleFrameResult DetectCircleCenter(
    const cv::Mat& bgr,
    const CircleMvpOptions& options = CircleMvpOptions{});

CircleBatchResult FuseCircleCenters(
    const std::vector<CircleFrameResult>& frames,
    const CircleMvpOptions& options = CircleMvpOptions{});

cv::Mat DrawCircleCenterResult(const cv::Mat& bgr,
                               const CircleFrameResult& frame,
                               const CircleBatchResult& batch);

}  // namespace calibration
}  // namespace letbe
