#include "letbe/motion_sequence.h"

#include <sstream>
#include <string>

namespace letbe {
namespace {

MotionResult MissingCallback(const std::string& name) {
  MotionResult result;
  result.code = MotionErrorCode::kInvalidTarget;
  result.message = "missing motion callback: " + name;
  return result;
}

MotionResult AddFailureContext(const MotionResult& failure,
                               const std::string& segment, bool carrying) {
  MotionResult result = failure;
  std::ostringstream message;
  message << "segment=" << segment
          << ", carrying=" << (carrying ? "true" : "false");
  if (!failure.message.empty()) {
    message << ": " << failure.message;
  }
  result.message = message.str();
  return result;
}

void Report(const MotionCallbacks& callbacks, const std::string& segment,
            SegmentPhase phase, bool carrying, const MotionResult& result) {
  if (!callbacks.report_segment) {
    return;
  }
  MotionSegmentEvent event;
  event.segment = segment;
  event.phase = phase;
  event.carrying = carrying;
  event.result = result;
  callbacks.report_segment(event);
}

template <typename Action>
MotionResult RunSegment(const MotionCallbacks& callbacks,
                        const std::string& segment, bool carrying_before,
                        bool carrying_after, Action action) {
  Report(callbacks, segment, SegmentPhase::kStarted, carrying_before,
         MotionResult{});
  MotionResult result = action();
  if (!result.ok) {
    result = AddFailureContext(result, segment, carrying_before);
    Report(callbacks, segment, SegmentPhase::kFailed, carrying_before, result);
    return result;
  }
  Report(callbacks, segment, SegmentPhase::kCompleted, carrying_after, result);
  return result;
}

}  // namespace

MotionResult ExecutePreparedStep(const PreparedPickPlaceStep& step,
                                 const MotionCallbacks& callbacks) {
  if (!callbacks.move_pose) {
    return MissingCallback("move_pose");
  }
  if (!callbacks.set_suction) {
    return MissingCallback("set_suction");
  }
  if (step.use_joint_transfer && !callbacks.move_joint) {
    return MissingCallback("move_joint");
  }

  MotionResult result = RunSegment(callbacks, "pick_approach", false, false,
                                   [&] {
                                     return callbacks.move_pose(step.poses[0],
                                                                false);
                                   });
  if (!result.ok) {
    return result;
  }

  result = RunSegment(callbacks, "pick_contact", false, false, [&] {
    return callbacks.move_pose(step.poses[1], true);
  });
  if (!result.ok) {
    return result;
  }

  result = RunSegment(callbacks, "suction_on", false, true, [&] {
    return callbacks.set_suction(true);
  });
  if (!result.ok) {
    return result;
  }
  const bool carrying = true;

  result = RunSegment(callbacks, "pick_lift", carrying, carrying, [&] {
    return callbacks.move_pose(step.poses[2], true);
  });
  if (!result.ok) {
    return result;
  }

  result = RunSegment(callbacks, "transfer", carrying, carrying, [&] {
    if (step.use_joint_transfer) {
      return callbacks.move_joint(step.transfer_joints);
    }
    return callbacks.move_pose(step.poses[3], false);
  });
  if (!result.ok) {
    return result;
  }

  result = RunSegment(callbacks, "place_contact", carrying, carrying, [&] {
    return callbacks.move_pose(step.poses[4], true);
  });
  if (!result.ok) {
    return result;
  }

  result = RunSegment(callbacks, "suction_off", carrying, false, [&] {
    return callbacks.set_suction(false);
  });
  if (!result.ok) {
    return result;
  }

  result = RunSegment(callbacks, "place_lift", false, false, [&] {
    return callbacks.move_pose(step.poses[5], true);
  });
  if (!result.ok) {
    return result;
  }
  result.message = "step completed";
  return result;
}

}  // namespace letbe
