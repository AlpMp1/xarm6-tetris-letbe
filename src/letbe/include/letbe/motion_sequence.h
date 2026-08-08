#pragma once

#include <array>
#include <functional>
#include <string>

#include "letbe/motion_result.h"

namespace letbe {

using MovePoseFn = std::function<MotionResult(const Pose6&, bool wait)>;
using MoveJointFn = std::function<MotionResult(const Joint6&)>;
using SetSuctionFn = std::function<MotionResult(bool)>;

enum class SegmentPhase {
  kStarted,
  kCompleted,
  kFailed,
};

struct MotionSegmentEvent {
  std::string segment;
  SegmentPhase phase = SegmentPhase::kStarted;
  bool carrying = false;
  MotionResult result;
};

using ReportSegmentFn = std::function<void(const MotionSegmentEvent&)>;

struct PreparedPickPlaceStep {
  int step_index = 0;
  std::array<Pose6, 6> poses{};
  bool use_joint_transfer = false;
  Joint6 transfer_joints{};
};

struct MotionCallbacks {
  MovePoseFn move_pose;
  MoveJointFn move_joint;
  SetSuctionFn set_suction;
  ReportSegmentFn report_segment;
};

MotionResult ExecutePreparedStep(const PreparedPickPlaceStep& step,
                                 const MotionCallbacks& callbacks);

}  // namespace letbe
