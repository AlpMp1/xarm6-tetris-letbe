#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "letbe/motion_sequence.h"

namespace {

using letbe::Joint6;
using letbe::MotionCallbacks;
using letbe::MotionErrorCode;
using letbe::MotionResult;
using letbe::Pose6;
using letbe::PreparedPickPlaceStep;
using letbe::SegmentPhase;
using letbe::TransferMotionResult;

MotionResult Success() {
  MotionResult result;
  result.ok = true;
  return result;
}

MotionResult Failure(MotionErrorCode code, int controller_ret = 0) {
  MotionResult result;
  result.code = code;
  result.controller_ret = controller_ret;
  result.message = "injected failure";
  return result;
}

TransferMotionResult TransferSuccess(
    const std::string& mode = "cartesian_fallback") {
  return {Success(), mode};
}

PreparedPickPlaceStep ExampleStep() {
  PreparedPickPlaceStep step;
  step.step_index = 7;
  for (std::size_t i = 0; i < step.poses.size(); ++i) {
    step.poses[i][0] = static_cast<double>(i);
  }
  step.transfer_joint_candidates.push_back(
      Joint6{1.0, 2.0, 3.0, 4.0, 5.0, 6.0});
  return step;
}

TEST(MotionSequenceTest, TransportFailureStopsBeforeSuction) {
  int pose_calls = 0;
  int suction_calls = 0;
  MotionCallbacks callbacks;
  callbacks.move_pose = [&](const Pose6&, bool) {
    ++pose_calls;
    return Failure(MotionErrorCode::kTransport);
  };
  callbacks.move_transfer_to_contact =
      [](const std::vector<Joint6>&, const Pose6&, const Pose6&) {
    return TransferSuccess();
  };
  callbacks.set_suction = [&](bool) {
    ++suction_calls;
    return Success();
  };

  const MotionResult result =
      letbe::ExecutePreparedStep(ExampleStep(), callbacks);

  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.code, MotionErrorCode::kTransport);
  EXPECT_EQ(pose_calls, 1);
  EXPECT_EQ(suction_calls, 0);
}

TEST(MotionSequenceTest, ControllerRejectionStopsAtFailedSegment) {
  int pose_calls = 0;
  int suction_calls = 0;
  MotionCallbacks callbacks;
  callbacks.move_pose = [&](const Pose6&, bool) {
    ++pose_calls;
    return pose_calls == 2
               ? Failure(MotionErrorCode::kControllerRejected, 9)
               : Success();
  };
  callbacks.move_transfer_to_contact =
      [](const std::vector<Joint6>&, const Pose6&, const Pose6&) {
    return TransferSuccess();
  };
  callbacks.set_suction = [&](bool) {
    ++suction_calls;
    return Success();
  };

  const MotionResult result =
      letbe::ExecutePreparedStep(ExampleStep(), callbacks);

  EXPECT_EQ(result.code, MotionErrorCode::kControllerRejected);
  EXPECT_EQ(result.controller_ret, 9);
  EXPECT_EQ(pose_calls, 2);
  EXPECT_EQ(suction_calls, 0);
}

TEST(MotionSequenceTest, ArrivalTimeoutStopsBeforeSuction) {
  int pose_calls = 0;
  int suction_calls = 0;
  MotionCallbacks callbacks;
  callbacks.move_pose = [&](const Pose6&, bool) {
    ++pose_calls;
    return pose_calls == 2 ? Failure(MotionErrorCode::kTimeout) : Success();
  };
  callbacks.move_transfer_to_contact =
      [](const std::vector<Joint6>&, const Pose6&, const Pose6&) {
    return TransferSuccess();
  };
  callbacks.set_suction = [&](bool) {
    ++suction_calls;
    return Success();
  };

  const MotionResult result =
      letbe::ExecutePreparedStep(ExampleStep(), callbacks);

  EXPECT_EQ(result.code, MotionErrorCode::kTimeout);
  EXPECT_EQ(pose_calls, 2);
  EXPECT_EQ(suction_calls, 0);
}

TEST(MotionSequenceTest, FailureWhileCarryingKeepsSuctionOnAndStopsMotion) {
  int pose_calls = 0;
  std::vector<bool> suction_values;
  MotionCallbacks callbacks;
  callbacks.move_pose = [&](const Pose6&, bool) {
    ++pose_calls;
    return pose_calls == 3 ? Failure(MotionErrorCode::kRobotError) : Success();
  };
  callbacks.move_transfer_to_contact =
      [](const std::vector<Joint6>&, const Pose6&, const Pose6&) {
    return TransferSuccess();
  };
  callbacks.set_suction = [&](bool enabled) {
    suction_values.push_back(enabled);
    return Success();
  };

  const MotionResult result =
      letbe::ExecutePreparedStep(ExampleStep(), callbacks);

  EXPECT_EQ(result.code, MotionErrorCode::kRobotError);
  EXPECT_EQ(pose_calls, 3);
  EXPECT_EQ(suction_values, std::vector<bool>({true}));
  EXPECT_NE(result.message.find("carrying=true"), std::string::npos);
}

TEST(MotionSequenceTest, TransferTransactionOwnsApproachAndContact) {
  PreparedPickPlaceStep step = ExampleStep();
  step.transfer_joint_candidates.clear();
  std::vector<std::string> operations;
  MotionCallbacks callbacks;
  callbacks.move_pose = [&](const Pose6& pose, bool wait) {
    operations.push_back("pose" + std::to_string(static_cast<int>(pose[0])) +
                         (wait ? ":wait" : ":queue"));
    return Success();
  };
  callbacks.move_transfer_to_contact =
      [&](const std::vector<Joint6>& candidates, const Pose6& approach,
          const Pose6& contact) {
    EXPECT_TRUE(candidates.empty());
    operations.push_back(
        "transfer" + std::to_string(static_cast<int>(approach[0])) + "->" +
        std::to_string(static_cast<int>(contact[0])));
    return TransferSuccess();
  };
  callbacks.set_suction = [&](bool enabled) {
    operations.push_back(enabled ? "suction:on" : "suction:off");
    return Success();
  };

  const MotionResult result =
      letbe::ExecutePreparedStep(step, callbacks);

  EXPECT_TRUE(result.ok);
  EXPECT_EQ(operations,
            std::vector<std::string>({"pose0:queue", "pose1:wait",
                                      "suction:on", "pose2:wait",
                                      "transfer3->4", "suction:off",
                                      "pose5:wait"}));
}

TEST(MotionSequenceTest, JointTransferReplacesCartesianTransferApproach) {
  PreparedPickPlaceStep step = ExampleStep();
  std::vector<std::string> operations;
  MotionCallbacks callbacks;
  callbacks.move_pose = [&](const Pose6& pose, bool wait) {
    operations.push_back("pose" + std::to_string(static_cast<int>(pose[0])) +
                         (wait ? ":wait" : ":queue"));
    return Success();
  };
  callbacks.move_transfer_to_contact =
      [&](const std::vector<Joint6>& candidates, const Pose6& approach,
          const Pose6& contact) {
    operations.push_back("joint");
    EXPECT_EQ(candidates, step.transfer_joint_candidates);
    EXPECT_EQ(3.0, approach[0]);
    EXPECT_EQ(4.0, contact[0]);
    return TransferSuccess("joint_blended");
  };
  callbacks.set_suction = [&](bool enabled) {
    operations.push_back(enabled ? "suction:on" : "suction:off");
    return Success();
  };

  const MotionResult result = letbe::ExecutePreparedStep(step, callbacks);

  EXPECT_TRUE(result.ok);
  EXPECT_EQ(operations,
            std::vector<std::string>({"pose0:queue", "pose1:wait",
                                      "suction:on", "pose2:wait", "joint",
                                      "suction:off", "pose5:wait"}));
}

TEST(MotionSequenceTest, PipelinedCartesianQueuesBothHighSegments) {
  PreparedPickPlaceStep step = ExampleStep();
  step.transfer_joint_candidates.clear();
  step.wait_for_pick_lift = false;
  step.wait_for_place_lift = false;
  std::vector<std::string> operations;
  MotionCallbacks callbacks;
  callbacks.move_pose = [&](const Pose6& pose, bool wait) {
    operations.push_back("pose" + std::to_string(static_cast<int>(pose[0])) +
                         (wait ? ":wait" : ":queue"));
    return Success();
  };
  callbacks.move_transfer_to_contact =
      [&](const std::vector<Joint6>&, const Pose6&, const Pose6&) {
        operations.push_back("transfer");
        return TransferSuccess();
      };
  callbacks.set_suction = [&](bool enabled) {
    operations.push_back(enabled ? "suction:on" : "suction:off");
    return Success();
  };

  ASSERT_TRUE(letbe::ExecutePreparedStep(step, callbacks).ok);
  EXPECT_EQ(operations,
            std::vector<std::string>({"pose0:queue", "pose1:wait",
                                      "suction:on", "pose2:queue",
                                      "transfer", "suction:off",
                                      "pose5:queue"}));
}

TEST(MotionSequenceTest, JointCandidateStillWaitsForPickLift) {
  PreparedPickPlaceStep step = ExampleStep();
  step.wait_for_pick_lift = true;
  step.wait_for_place_lift = false;
  std::vector<std::string> high_segment_calls;
  MotionCallbacks callbacks;
  callbacks.move_pose = [&](const Pose6& pose, bool wait) {
    if (pose[0] == 2.0 || pose[0] == 5.0) {
      high_segment_calls.push_back(
          "pose" + std::to_string(static_cast<int>(pose[0])) +
          (wait ? ":wait" : ":queue"));
    }
    return Success();
  };
  callbacks.move_transfer_to_contact =
      [](const std::vector<Joint6>&, const Pose6&, const Pose6&) {
        return TransferSuccess("joint_blended");
      };
  callbacks.set_suction = [](bool) { return Success(); };

  ASSERT_TRUE(letbe::ExecutePreparedStep(step, callbacks).ok);
  EXPECT_EQ(high_segment_calls,
            std::vector<std::string>({"pose2:wait", "pose5:queue"}));
}

TEST(MotionSequenceTest, FinalStepAlwaysWaitsForPlaceLift) {
  PreparedPickPlaceStep step = ExampleStep();
  step.wait_for_pick_lift = false;
  step.wait_for_place_lift = true;
  bool place_lift_wait = false;
  MotionCallbacks callbacks;
  callbacks.move_pose = [&](const Pose6& pose, bool wait) {
    if (pose[0] == 5.0) {
      place_lift_wait = wait;
    }
    return Success();
  };
  callbacks.move_transfer_to_contact =
      [](const std::vector<Joint6>&, const Pose6&, const Pose6&) {
        return TransferSuccess();
      };
  callbacks.set_suction = [](bool) { return Success(); };

  ASSERT_TRUE(letbe::ExecutePreparedStep(step, callbacks).ok);
  EXPECT_TRUE(place_lift_wait);
}

TEST(MotionSequenceTest, JointTransferFailureKeepsSuctionAndNeverDescends) {
  PreparedPickPlaceStep step = ExampleStep();
  std::vector<std::string> operations;
  MotionCallbacks callbacks;
  callbacks.move_pose = [&](const Pose6& pose, bool) {
    operations.push_back("pose" + std::to_string(static_cast<int>(pose[0])));
    return Success();
  };
  callbacks.move_transfer_to_contact =
      [&](const std::vector<Joint6>&, const Pose6&, const Pose6&) {
    operations.push_back("joint:failed");
    return TransferMotionResult{
        Failure(MotionErrorCode::kControllerRejected, 17), "joint_blended"};
  };
  callbacks.set_suction = [&](bool enabled) {
    operations.push_back(enabled ? "suction:on" : "suction:off");
    return Success();
  };

  const MotionResult result = letbe::ExecutePreparedStep(step, callbacks);

  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.code, MotionErrorCode::kControllerRejected);
  EXPECT_EQ(result.controller_ret, 17);
  EXPECT_EQ(operations,
            std::vector<std::string>({"pose0", "pose1", "suction:on",
                                      "pose2", "joint:failed"}));
  EXPECT_NE(result.message.find("carrying=true"), std::string::npos);
}

TEST(MotionSequenceTest, ReportsBothSidesOfEverySuccessfulSegment) {
  std::vector<std::string> events;
  MotionCallbacks callbacks;
  callbacks.move_pose = [](const Pose6&, bool) { return Success(); };
  callbacks.move_transfer_to_contact =
      [](const std::vector<Joint6>&, const Pose6&, const Pose6&) {
    return TransferSuccess();
  };
  callbacks.set_suction = [](bool) { return Success(); };
  callbacks.report_segment = [&](const letbe::MotionSegmentEvent& event) {
    const char* phase =
        event.phase == SegmentPhase::kStarted ? "start" : "complete";
    events.push_back(event.segment + ":" + phase +
                     (event.carrying ? ":carrying" : ":empty"));
  };

  ASSERT_TRUE(letbe::ExecutePreparedStep(ExampleStep(), callbacks).ok);
  EXPECT_EQ(events,
            std::vector<std::string>({
                "pick_approach:start:empty", "pick_approach:complete:empty",
                "pick_contact:start:empty", "pick_contact:complete:empty",
                "suction_on:start:empty", "suction_on:complete:carrying",
                "pick_lift:start:carrying", "pick_lift:complete:carrying",
                "transfer_to_contact:start:carrying",
                "transfer_to_contact:complete:carrying",
                "suction_off:start:carrying", "suction_off:complete:empty",
                "place_lift:start:empty", "place_lift:complete:empty"}));
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
