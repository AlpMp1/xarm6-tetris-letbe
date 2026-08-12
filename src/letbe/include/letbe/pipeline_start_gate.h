#pragma once

#include <mutex>

#include "letbe/motion_result.h"
#include "letbe/robot_state_snapshot.h"

namespace letbe {

class PipelineStartGate {
 public:
  void AuthorizeQueuedTail();
  MotionResult ValidateAndConsume(const RobotStateSnapshot& state,
                                  double now_sec,
                                  double feedback_timeout_sec,
                                  bool* continued_queued_tail = nullptr);

 private:
  std::mutex mutex_;
  bool queued_tail_authorized_ = false;
};

}  // namespace letbe
