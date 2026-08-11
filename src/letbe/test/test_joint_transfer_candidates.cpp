#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "letbe/joint_transfer_candidates.h"

namespace {

constexpr double kPi = 3.14159265358979323846;
double Rad(double degrees) { return degrees * kPi / 180.0; }

letbe::Pose6 TargetPose() { return {300.0, 50.0, 200.0, 3.14, 0.0, 0.2}; }

letbe::IkResult ValidIk(double j6_deg) {
  letbe::IkResult result;
  result.ok = true;
  result.joints = {0.1, 0.2, 0.3, 0.4, 0.5, Rad(j6_deg)};
  return result;
}

TEST(JointTransferCandidatesTest,
     StopsAtConfiguredAttemptsAndKeepsValidUniqueCandidates) {
  int calls = 0;
  const auto result = letbe::PrepareJointCandidates(
      TargetPose(), 3,
      [&](const letbe::Pose6&) {
        ++calls;
        return calls == 1 ? letbe::IkResult{} : ValidIk(10.0 * calls);
      },
      [](const letbe::Joint6&) {
        letbe::FkResult result;
        result.ok = true;
        result.pose = TargetPose();
        return result;
      });
  EXPECT_EQ(calls, 3);
  EXPECT_EQ(result.ik_calls, 3);
  EXPECT_EQ(result.fk_calls, 2);
  EXPECT_EQ(result.candidates.size(), 2u);
}

TEST(JointTransferCandidatesTest, ReturnsFallbackReadyWhenEveryIkFails) {
  const auto result = letbe::PrepareJointCandidates(
      TargetPose(), 3, [](const letbe::Pose6&) { return letbe::IkResult{}; },
      [](const letbe::Joint6&) { return letbe::FkResult{}; });
  EXPECT_TRUE(result.candidates.empty());
  EXPECT_EQ(result.ik_calls, 3);
  EXPECT_EQ(result.fk_calls, 0);
  EXPECT_FALSE(result.reason.empty());
}

TEST(JointTransferCandidatesTest, StopsRetryingWhenSolverRepeatsSameBranch) {
  int calls = 0;
  const auto result = letbe::PrepareJointCandidates(
      TargetPose(), 3,
      [&](const letbe::Pose6&) {
        ++calls;
        return calls < 3 ? ValidIk(20.0) : ValidIk(40.0);
      },
      [](const letbe::Joint6& joints) {
        letbe::FkResult result;
        result.ok = true;
        result.pose = TargetPose();
        if (joints[5] > Rad(30.0)) {
          result.pose[0] += 1.0;
        }
        return result;
      });
  ASSERT_EQ(result.candidates.size(), 1u);
  EXPECT_NEAR(result.candidates.front()[5], Rad(20.0), 1e-12);
  EXPECT_EQ(calls, 2);
  EXPECT_EQ(result.ik_calls, 2);
  EXPECT_EQ(result.fk_calls, 1);
}

TEST(JointTransferCandidatesTest, ChoosesPositiveEquivalentNearLiveJ6) {
  letbe::Joint6 live{};
  live[5] = Rad(350.0);
  const auto selected = letbe::SelectLiveJointCandidate(
      live, {ValidIk(-10.0).joints}, letbe::TransferMotionConfig{});
  ASSERT_TRUE(selected.use_joint_transfer) << selected.reason;
  EXPECT_NEAR(selected.target[5], Rad(350.0), 1e-12);
}

TEST(JointTransferCandidatesTest, ChoosesNegativeEquivalentNearLiveJ6) {
  letbe::Joint6 live{};
  live[5] = Rad(-350.0);
  const auto selected = letbe::SelectLiveJointCandidate(
      live, {ValidIk(10.0).joints}, letbe::TransferMotionConfig{});
  ASSERT_TRUE(selected.use_joint_transfer) << selected.reason;
  EXPECT_NEAR(selected.target[5], Rad(-350.0), 1e-12);
}

TEST(JointTransferCandidatesTest, RejectsUnsafeOtherJointAndJ6Jumps) {
  letbe::TransferMotionConfig config;
  config.max_other_joint_jump_deg = 30.0;
  config.max_j6_jump_deg = 20.0;
  letbe::Joint6 live{};
  const auto selected = letbe::SelectLiveJointCandidate(
      live, {letbe::Joint6{Rad(40.0), 0, 0, 0, 0, Rad(30.0)}}, config);
  EXPECT_FALSE(selected.use_joint_transfer);
  EXPECT_TRUE(selected.ranked_candidates.empty());
  EXPECT_FALSE(selected.reason.empty());
}

TEST(JointTransferCandidatesTest, RanksByTotalAbsoluteJointTravel) {
  letbe::Joint6 live{};
  const letbe::Joint6 farther{Rad(20), 0, 0, 0, 0, Rad(30)};
  const letbe::Joint6 nearer{Rad(5), 0, 0, 0, 0, Rad(10)};
  const auto selected = letbe::SelectLiveJointCandidate(
      live, {farther, nearer}, letbe::TransferMotionConfig{});
  ASSERT_GE(selected.ranked_candidates.size(), 2u);
  EXPECT_NEAR(selected.ranked_candidates.front()[0], Rad(5), 1e-12);
  EXPECT_NEAR(selected.ranked_candidates.front()[5], Rad(10), 1e-12);
}

TEST(JointTransferCandidatesTest, RejectsUnavailableOrStaleLiveState) {
  letbe::RobotStateSnapshot state;
  std::string reason;

  EXPECT_FALSE(letbe::JointSelectionStateIsUsable(state, 10.0, 1.0,
                                                   &reason));
  EXPECT_NE(reason.find("unavailable"), std::string::npos);

  state.available = true;
  state.received_at_sec = 8.0;
  state.state = 2;
  reason.clear();
  EXPECT_FALSE(letbe::JointSelectionStateIsUsable(state, 10.0, 1.0,
                                                   &reason));
  EXPECT_NE(reason.find("stale"), std::string::npos);
}

TEST(JointTransferCandidatesTest, RequiresIdleErrorFreeFiniteLiveJoints) {
  letbe::RobotStateSnapshot state;
  state.available = true;
  state.received_at_sec = 9.5;
  state.state = 2;
  std::string reason;

  EXPECT_TRUE(letbe::JointSelectionStateIsUsable(state, 10.0, 1.0,
                                                  &reason));

  state.error = 12;
  EXPECT_FALSE(letbe::JointSelectionStateIsUsable(state, 10.0, 1.0,
                                                   &reason));
  state.error = 0;
  state.state = 1;
  EXPECT_FALSE(letbe::JointSelectionStateIsUsable(state, 10.0, 1.0,
                                                   &reason));
  state.state = 2;
  state.joints[5] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(letbe::JointSelectionStateIsUsable(state, 10.0, 1.0,
                                                   &reason));
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
