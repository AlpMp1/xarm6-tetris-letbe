#include "letbe/arrival_monitor.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace letbe {
namespace {

double WrappedAbsoluteDifference(double left, double right) {
  return std::abs(std::atan2(std::sin(left - right),
                            std::cos(left - right)));
}

bool StateValuesAreFinite(const RobotStateSnapshot& state) {
  const auto finite = [](double value) { return std::isfinite(value); };
  return std::all_of(state.pose.begin(), state.pose.end(), finite) &&
         std::all_of(state.joints.begin(), state.joints.end(), finite);
}

}  // namespace

ArrivalTarget ArrivalTarget::Cartesian(const Pose6& pose) {
  ArrivalTarget target;
  target.space = ArrivalSpace::kCartesian;
  target.values = pose;
  return target;
}

ArrivalTarget ArrivalTarget::Joint(const Joint6& joints) {
  ArrivalTarget target;
  target.space = ArrivalSpace::kJoint;
  target.values = joints;
  return target;
}

ArrivalMonitor::ArrivalMonitor(ArrivalTarget target, ArrivalLimits limits)
    : target_(std::move(target)), limits_(limits) {}

ArrivalObservation ArrivalMonitor::Fail(MotionErrorCode code,
                                        const std::string& message,
                                        const RobotStateSnapshot& state) {
  ArrivalObservation observation;
  observation.state = WaitState::kFailed;
  observation.result.code = code;
  observation.result.message = message;
  observation.result.final_state = state;
  terminal_ = observation;
  return observation;
}

ArrivalObservation ArrivalMonitor::Arrive(const RobotStateSnapshot& state) {
  ArrivalObservation observation;
  observation.state = WaitState::kArrived;
  observation.result.ok = true;
  observation.result.code = MotionErrorCode::kNone;
  observation.result.message = "target reached";
  observation.result.final_state = state;
  terminal_ = observation;
  return observation;
}

bool ArrivalMonitor::TargetIsValid() const {
  if (!std::all_of(target_.values.begin(), target_.values.end(),
                   [](double value) { return std::isfinite(value); })) {
    return false;
  }
  if (!std::isfinite(limits_.deadline_sec) ||
      !std::isfinite(limits_.feedback_timeout_sec) ||
      (limits_.feedback_after_sec.has_value() &&
       !std::isfinite(*limits_.feedback_after_sec)) ||
      limits_.feedback_timeout_sec <= 0.0 ||
      limits_.stable_samples <= 0) {
    return false;
  }
  if (target_.space == ArrivalSpace::kCartesian) {
    return std::isfinite(target_.position_tolerance_mm) &&
           target_.position_tolerance_mm > 0.0 &&
           std::isfinite(target_.orientation_tolerance_rad) &&
           target_.orientation_tolerance_rad > 0.0;
  }
  return std::isfinite(target_.joint_tolerance_rad) &&
         target_.joint_tolerance_rad > 0.0;
}

bool ArrivalMonitor::IsWithinTolerance(
    const RobotStateSnapshot& state) const {
  if (target_.space == ArrivalSpace::kJoint) {
    double maximum = 0.0;
    for (std::size_t i = 0; i < target_.values.size(); ++i) {
      maximum = std::max(maximum,
                         std::abs(state.joints[i] - target_.values[i]));
    }
    return maximum <= target_.joint_tolerance_rad;
  }

  double maximum_position = 0.0;
  for (std::size_t i = 0; i < 3; ++i) {
    maximum_position =
        std::max(maximum_position, std::abs(state.pose[i] - target_.values[i]));
  }
  double maximum_orientation = 0.0;
  for (std::size_t i = 3; i < 6; ++i) {
    maximum_orientation = std::max(
        maximum_orientation,
        WrappedAbsoluteDifference(state.pose[i], target_.values[i]));
  }
  return maximum_position <= target_.position_tolerance_mm &&
         maximum_orientation <= target_.orientation_tolerance_rad;
}

ArrivalObservation ArrivalMonitor::Observe(const RobotStateSnapshot& state,
                                           double now_sec) {
  if (terminal_.has_value()) {
    return *terminal_;
  }
  if (!state.available) {
    return Fail(MotionErrorCode::kFeedbackMissing,
                "robot feedback is unavailable", state);
  }
  if (!std::isfinite(now_sec) || !std::isfinite(state.received_at_sec) ||
      now_sec - state.received_at_sec > limits_.feedback_timeout_sec) {
    return Fail(MotionErrorCode::kFeedbackStale,
                "robot feedback is stale", state);
  }
  if (state.error != 0) {
    return Fail(MotionErrorCode::kRobotError,
                "robot reports a controller error", state);
  }
  if (now_sec >= limits_.deadline_sec) {
    return Fail(MotionErrorCode::kTimeout,
                "motion arrival deadline expired", state);
  }
  if (!TargetIsValid()) {
    return Fail(MotionErrorCode::kInvalidTarget,
                "arrival target or limits are invalid", state);
  }
  if (!StateValuesAreFinite(state)) {
    return Fail(MotionErrorCode::kUnsafeState,
                "robot feedback contains a non-finite value", state);
  }
  if (limits_.feedback_after_sec.has_value() &&
      state.received_at_sec <= *limits_.feedback_after_sec) {
    ArrivalObservation waiting;
    waiting.result.final_state = state;
    return waiting;
  }
  if (last_feedback_sec_.has_value() &&
      state.received_at_sec <= *last_feedback_sec_) {
    ArrivalObservation waiting;
    waiting.result.final_state = state;
    return waiting;
  }
  last_feedback_sec_ = state.received_at_sec;
  // xArm feedback state 1 means the controller is still moving and state 2
  // means the queued motion is complete. Selected final targets must not be
  // accepted merely because the arm passes through their tolerance window.
  if ((target_.space == ArrivalSpace::kJoint || target_.require_idle) &&
      state.state != 2) {
    stable_count_ = 0;
    ArrivalObservation waiting;
    waiting.result.final_state = state;
    return waiting;
  }
  if (!IsWithinTolerance(state)) {
    stable_count_ = 0;
    ArrivalObservation waiting;
    waiting.result.final_state = state;
    return waiting;
  }
  ++stable_count_;
  if (stable_count_ >= limits_.stable_samples) {
    return Arrive(state);
  }
  ArrivalObservation waiting;
  waiting.result.final_state = state;
  return waiting;
}

}  // namespace letbe
