#include "letbe/pipeline_start_gate.h"

#include <algorithm>
#include <cmath>
#include <string>

namespace letbe {
namespace {

MotionResult Failure(MotionErrorCode code, const std::string& message,
                     const RobotStateSnapshot& state) {
  MotionResult result;
  result.code = code;
  result.message = message;
  result.final_state = state;
  return result;
}

bool StateValuesAreFinite(const RobotStateSnapshot& state) {
  const auto finite = [](double value) { return std::isfinite(value); };
  return std::all_of(state.pose.begin(), state.pose.end(), finite) &&
         std::all_of(state.joints.begin(), state.joints.end(), finite);
}

}  // namespace

void PipelineStartGate::AuthorizeQueuedTail() {
  std::lock_guard<std::mutex> lock(mutex_);
  queued_tail_authorized_ = true;
}

MotionResult PipelineStartGate::ValidateAndConsume(
    const RobotStateSnapshot& state, double now_sec,
    double feedback_timeout_sec, bool* continued_queued_tail) {
  bool queued_tail_authorized = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    queued_tail_authorized = queued_tail_authorized_;
    queued_tail_authorized_ = false;
  }
  if (continued_queued_tail != nullptr) {
    *continued_queued_tail = queued_tail_authorized;
  }

  if (!state.available) {
    return Failure(MotionErrorCode::kFeedbackMissing,
                   "robot feedback is unavailable", state);
  }
  if (!std::isfinite(now_sec) || !std::isfinite(state.received_at_sec) ||
      !std::isfinite(feedback_timeout_sec) || feedback_timeout_sec <= 0.0 ||
      !StateValuesAreFinite(state)) {
    return Failure(MotionErrorCode::kUnsafeState,
                   "robot feedback or pipeline limits are invalid", state);
  }
  if (now_sec - state.received_at_sec > feedback_timeout_sec) {
    return Failure(MotionErrorCode::kFeedbackStale,
                   "robot feedback is stale", state);
  }
  if (state.error != 0) {
    return Failure(MotionErrorCode::kRobotError,
                   "robot reports a controller error", state);
  }
  if (state.state != 2 && !(state.state == 1 && queued_tail_authorized)) {
    return Failure(
        MotionErrorCode::kUnsafeState,
        "robot is moving without an authorized queued pipeline tail", state);
  }

  MotionResult result;
  result.ok = true;
  result.code = MotionErrorCode::kNone;
  result.message = state.state == 1 ? "authorized queued tail consumed"
                                    : "robot is idle and ready";
  result.final_state = state;
  return result;
}

}  // namespace letbe
