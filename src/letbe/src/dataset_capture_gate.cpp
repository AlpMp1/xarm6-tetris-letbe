#include "letbe/dataset_capture_gate.h"

#include <algorithm>
#include <cmath>

namespace letbe {
namespace {

CaptureReadiness NotReady(const std::string& code,
                          const std::string& message,
                          std::uint64_t new_frames,
                          double settle_elapsed_sec) {
  return {false, code, message, new_frames, settle_elapsed_sec};
}

}  // namespace

DatasetCaptureGate::DatasetCaptureGate(DatasetCaptureGateConfig config)
    : config_(config) {
  if (!std::isfinite(config_.required_settle_sec) ||
      config_.required_settle_sec < 0.0) {
    config_.required_settle_sec = 0.0;
  }
  if (!std::isfinite(config_.max_frame_age_sec) ||
      config_.max_frame_age_sec < 0.0) {
    config_.max_frame_age_sec = 1.0;
  }
}

void DatasetCaptureGate::MarkParametersChanged(
    std::uint64_t frame_generation, double now_sec) {
  changed_at_generation_ = frame_generation;
  changed_at_sec_ = std::isfinite(now_sec) ? now_sec : 0.0;
}

CaptureReadiness DatasetCaptureGate::Observe(
    const CaptureObservation& observation) const {
  const std::uint64_t new_frames =
      observation.frame_generation >= changed_at_generation_
          ? observation.frame_generation - changed_at_generation_
          : 0;
  const double settle_elapsed =
      std::isfinite(observation.now_sec) &&
              observation.now_sec >= changed_at_sec_
          ? observation.now_sec - changed_at_sec_
          : 0.0;

  if (observation.frame_generation == 0) {
    return NotReady("no_frame", "尚未收到相机图像", new_frames,
                    settle_elapsed);
  }

  const bool timestamps_valid =
      std::isfinite(observation.frame_received_at_sec) &&
      std::isfinite(observation.now_sec) &&
      observation.frame_received_at_sec >= 0.0 &&
      observation.now_sec >= observation.frame_received_at_sec;
  if (!timestamps_valid ||
      observation.now_sec - observation.frame_received_at_sec >
          config_.max_frame_age_sec) {
    return NotReady("stale_frame", "相机图像已过期", new_frames,
                    settle_elapsed);
  }
  if (!observation.camera_settings_verified) {
    return NotReady("camera_settings_unverified", "相机参数尚未完成回读确认",
                    new_frames, settle_elapsed);
  }
  if (observation.save_in_progress) {
    return NotReady("save_in_progress", "上一张图片仍在保存", new_frames,
                    settle_elapsed);
  }
  if (new_frames < config_.required_new_frames ||
      settle_elapsed + 1e-12 < config_.required_settle_sec) {
    return NotReady("camera_settling", "等待相机参数稳定", new_frames,
                    settle_elapsed);
  }
  return {true, "ready", "可以保存", new_frames, settle_elapsed};
}

}  // namespace letbe

