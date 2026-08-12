#pragma once

#include <array>
#include <functional>
#include <string>
#include <vector>

#include "letbe/motion_result.h"

namespace letbe {

using MovePoseFn = std::function<MotionResult(const Pose6&, bool wait)>;
using SetSuctionFn = std::function<MotionResult(bool)>;

struct TransferMotionResult {
  MotionResult motion;
  std::string mode = "cartesian_fallback";
};

using MoveTransferToContactFn = std::function<TransferMotionResult(
    const std::vector<Joint6>& candidates, const Pose6& approach_target,
    const Pose6& contact_target)>;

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
  std::vector<Joint6> transfer_joint_candidates;
  bool wait_for_pick_lift = true;
  bool wait_for_place_lift = true;
};

struct MotionCallbacks {
  MovePoseFn move_pose;
  MoveTransferToContactFn move_transfer_to_contact;
  SetSuctionFn set_suction;
  ReportSegmentFn report_segment;
};

MotionResult ExecutePreparedStep(const PreparedPickPlaceStep& step,
                                 const MotionCallbacks& callbacks);

}  // namespace letbe
