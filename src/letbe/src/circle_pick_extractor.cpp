#include "letbe/circle_pick_extractor.h"

#include <cctype>
#include <iomanip>
#include <limits>
#include <sstream>

namespace letbe {
namespace calibration {

std::optional<std::string> NextCalibrationLabel(const std::string& label) {
  if (label.empty()) {
    return std::nullopt;
  }
  std::size_t digit_begin = label.size();
  while (digit_begin > 0 &&
         std::isdigit(static_cast<unsigned char>(label[digit_begin - 1])) != 0) {
    --digit_begin;
  }
  if (digit_begin == label.size()) {
    return std::nullopt;
  }

  const std::string digits = label.substr(digit_begin);
  unsigned long long index = 0;
  try {
    std::size_t parsed = 0;
    index = std::stoull(digits, &parsed);
    if (parsed != digits.size() || index == 0 ||
        index == std::numeric_limits<unsigned long long>::max()) {
      return std::nullopt;
    }
  } catch (const std::exception&) {
    return std::nullopt;
  }

  std::ostringstream next;
  next << label.substr(0, digit_begin) << std::setw(static_cast<int>(digits.size()))
       << std::setfill('0') << (index + 1);
  return next.str();
}

CirclePickExtractionResult ExtractCirclePickPoint(
    const std::vector<cv::Mat>& frames,
    const std::string& label,
    const CircleMvpOptions& options) {
  CirclePickExtractionResult result;
  if (frames.size() != static_cast<std::size_t>(options.frame_count)) {
    result.status = "WRONG_FRAME_COUNT";
    return result;
  }

  const std::optional<std::string> next_label =
      NextCalibrationLabel(label);
  if (!next_label.has_value()) {
    result.status = "INVALID_LABEL";
    return result;
  }

  std::vector<CircleFrameResult> detections;
  detections.reserve(frames.size());
  for (const cv::Mat& frame : frames) {
    detections.push_back(DetectCircleCenter(frame, options));
  }
  const CircleBatchResult batch = FuseCircleCenters(detections, options);
  if (!batch.ok) {
    result.status = batch.status;
    return result;
  }
  if (batch.representative_index >= frames.size()) {
    result.status = "INVALID_REPRESENTATIVE";
    return result;
  }

  const CircleFrameResult& representative =
      detections[batch.representative_index];
  result.ok = true;
  result.status = "OK";
  result.label = label;
  result.next_label = *next_label;
  result.center = batch.center;
  result.representative_index = batch.representative_index;
  result.valid_frames = batch.valid_frames;
  result.center_mad_px = batch.center_mad_px;
  result.center_max_error_px = batch.center_max_error_px;
  result.midpoint_error_px = representative.midpoint_error_px;
  result.representative_frame = frames[batch.representative_index].clone();
  result.debug_image =
      DrawCircleCenterResult(result.representative_frame, representative, batch);
  result.mask = representative.mask.clone();
  return result;
}

}  // namespace calibration
}  // namespace letbe
