#pragma once

#include <cstdint>
#include <string>

namespace letbe {

enum class RobotConnectionPhase {
  kStopped,
  kStarting,
  kReady,
  kFailed,
};

struct RobotConnectionSnapshot {
  RobotConnectionPhase phase = RobotConnectionPhase::kStopped;
  std::string requested_ip;
  bool process_running = false;
  bool feedback_fresh = false;
  bool calibration_confirmed = false;
  std::uint64_t feedback_generation = 0;
  double feedback_age_sec = 0.0;
  std::string reason;
};

const char* ToCString(RobotConnectionPhase phase);

bool ValidateIpv4Literal(const std::string& input,
                         std::string* normalized,
                         std::string* error);

class RobotConnectionTracker {
 public:
  void Start(const std::string& ip, double now_sec,
             std::uint64_t feedback_generation);
  void Stop();
  void OnFeedback(std::uint64_t generation, double now_sec);
  bool ConfirmCalibration(const RobotConnectionSnapshot& current,
                          std::string* error);
  RobotConnectionSnapshot Snapshot(double now_sec, bool process_running,
                                   double connect_timeout_sec,
                                   double freshness_sec) const;

 private:
  bool started_ = false;
  std::string requested_ip_;
  std::string calibration_confirmed_ip_;
  double start_time_sec_ = 0.0;
  std::uint64_t start_feedback_generation_ = 0;
  std::uint64_t latest_feedback_generation_ = 0;
  double latest_feedback_time_sec_ = 0.0;
};

}  // namespace letbe
