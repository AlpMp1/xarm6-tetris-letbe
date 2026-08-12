#pragma once

#include <cstdint>
#include <string>

namespace letbe {

struct DatasetCaptureGateConfig {
  std::uint64_t required_new_frames = 10;
  double required_settle_sec = 0.8;
  double max_frame_age_sec = 1.0;
};

struct CaptureObservation {
  std::uint64_t frame_generation = 0;
  double frame_received_at_sec = 0.0;
  double now_sec = 0.0;
  bool camera_settings_verified = false;
  bool save_in_progress = false;
};

struct CaptureReadiness {
  bool ready = false;
  std::string code;
  std::string message;
  std::uint64_t new_frames = 0;
  double settle_elapsed_sec = 0.0;
};

class DatasetCaptureGate {
 public:
  explicit DatasetCaptureGate(DatasetCaptureGateConfig config);

  void MarkParametersChanged(std::uint64_t frame_generation, double now_sec);
  CaptureReadiness Observe(const CaptureObservation& observation) const;

 private:
  DatasetCaptureGateConfig config_;
  std::uint64_t changed_at_generation_ = 0;
  double changed_at_sec_ = 0.0;
};

}  // namespace letbe

