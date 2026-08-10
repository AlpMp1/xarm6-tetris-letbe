#pragma once

#include <vector>

#include "letbe/j6_run_search.h"
#include "letbe/runtime_config.h"
#include "letbe/xarm_planning_client.h"

namespace letbe {

enum class ControllerMotionRole {
  kUnwind,
  kCartesian,
  kCartesianTransfer,
  kJointTransfer,
};

struct ControllerMotionPlanSegment {
  ControllerMotionSegment motion;
  ControllerMotionRole role = ControllerMotionRole::kCartesian;
  int command_step_index = 0;
};

struct ControllerMotionPlan {
  std::vector<ControllerMotionPlanSegment> segments;
};

ControllerMotionPlan BuildControllerMotionPlan(
    const std::vector<J6RunTransition>& steps,
    const MoveServiceConfig& move_config,
    const J6ControlConfig& j6_config,
    const TransferMotionConfig& transfer_config);

bool ApplyJointTransferFallback(
    const ControllerMotionPlan& plan, std::size_t failed_segment_index,
    std::vector<J6RunTransition>* steps);

}  // namespace letbe
