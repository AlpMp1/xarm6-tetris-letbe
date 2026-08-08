#pragma once

#include <string>

#include "letbe/robot_state_snapshot.h"

namespace letbe {

enum class MotionErrorCode {
  kNone,
  kTransport,
  kControllerRejected,
  kFeedbackMissing,
  kFeedbackStale,
  kRobotError,
  kTimeout,
  kHardJ6Limit,
  kInvalidTarget,
  kUnsafeState,
};

inline const char* ToString(MotionErrorCode code) {
  switch (code) {
    case MotionErrorCode::kNone:
      return "none";
    case MotionErrorCode::kTransport:
      return "transport";
    case MotionErrorCode::kControllerRejected:
      return "controller_rejected";
    case MotionErrorCode::kFeedbackMissing:
      return "feedback_missing";
    case MotionErrorCode::kFeedbackStale:
      return "feedback_stale";
    case MotionErrorCode::kRobotError:
      return "robot_error";
    case MotionErrorCode::kTimeout:
      return "timeout";
    case MotionErrorCode::kHardJ6Limit:
      return "hard_j6_limit";
    case MotionErrorCode::kInvalidTarget:
      return "invalid_target";
    case MotionErrorCode::kUnsafeState:
      return "unsafe_state";
  }
  return "unsafe_state";
}

struct MotionResult {
  bool ok = false;
  MotionErrorCode code = MotionErrorCode::kNone;
  int controller_ret = 0;
  std::string message;
  RobotStateSnapshot final_state;
};

}  // namespace letbe
