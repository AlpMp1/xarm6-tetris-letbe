#pragma once

#include <optional>

#include "letbe/motion_result.h"

namespace letbe {

enum class ArrivalSpace {
  kCartesian,
  kJoint,
};

struct ArrivalTarget {
  ArrivalSpace space = ArrivalSpace::kCartesian;
  Pose6 values{};
  double position_tolerance_mm = 1.0;
  double orientation_tolerance_rad = 0.02;
  double joint_tolerance_rad = 0.02;

  static ArrivalTarget Cartesian(const Pose6& pose);
  static ArrivalTarget Joint(const Joint6& joints);
};

struct ArrivalLimits {
  double deadline_sec = 0.0;
  double feedback_timeout_sec = 1.0;
  std::optional<double> feedback_after_sec;
  double j6_center_rad = 0.0;
  double hard_j6_limit_rad = 0.0;
  int stable_samples = 3;
};

enum class WaitState {
  kWaiting,
  kArrived,
  kFailed,
};

struct ArrivalObservation {
  WaitState state = WaitState::kWaiting;
  MotionResult result;
};

class ArrivalMonitor {
 public:
  ArrivalMonitor(ArrivalTarget target, ArrivalLimits limits);

  ArrivalObservation Observe(const RobotStateSnapshot& state, double now_sec);

 private:
  ArrivalObservation Fail(MotionErrorCode code, const std::string& message,
                          const RobotStateSnapshot& state);
  ArrivalObservation Arrive(const RobotStateSnapshot& state);
  bool TargetIsValid() const;
  bool IsWithinTolerance(const RobotStateSnapshot& state) const;

  ArrivalTarget target_;
  ArrivalLimits limits_;
  int stable_count_ = 0;
  std::optional<double> last_feedback_sec_;
  std::optional<ArrivalObservation> terminal_;
};

}  // namespace letbe
