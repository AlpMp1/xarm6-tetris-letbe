#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "letbe/arrival_monitor.h"

namespace {

using letbe::ArrivalLimits;
using letbe::ArrivalMonitor;
using letbe::ArrivalTarget;
using letbe::Joint6;
using letbe::MotionErrorCode;
using letbe::Pose6;
using letbe::RobotStateSnapshot;
using letbe::WaitState;

constexpr double kPi = 3.14159265358979323846;

ArrivalLimits SafeLimits() {
  ArrivalLimits limits;
  limits.deadline_sec = 10.0;
  limits.feedback_timeout_sec = 1.0;
  limits.stable_samples = 3;
  return limits;
}

RobotStateSnapshot StateAt(double received_at_sec) {
  RobotStateSnapshot state;
  state.available = true;
  state.state = 2;
  state.received_at_sec = received_at_sec;
  return state;
}

TEST(ArrivalMonitorTest, FailsWhenFeedbackIsMissing) {
  ArrivalMonitor monitor(ArrivalTarget::Joint(Joint6{}), SafeLimits());
  const auto observed = monitor.Observe(RobotStateSnapshot{}, 1.0);
  EXPECT_EQ(observed.state, WaitState::kFailed);
  EXPECT_EQ(observed.result.code, MotionErrorCode::kFeedbackMissing);
}

TEST(ArrivalMonitorTest, FailsWhenFeedbackIsOlderThanLimit) {
  ArrivalMonitor monitor(ArrivalTarget::Joint(Joint6{}), SafeLimits());
  const auto observed = monitor.Observe(StateAt(1.0), 2.01);
  EXPECT_EQ(observed.state, WaitState::kFailed);
  EXPECT_EQ(observed.result.code, MotionErrorCode::kFeedbackStale);
}

TEST(ArrivalMonitorTest, FailsOnControllerErrorBeforeTargetChecks) {
  ArrivalMonitor monitor(ArrivalTarget::Joint(Joint6{}), SafeLimits());
  RobotStateSnapshot state = StateAt(1.0);
  state.error = 23;
  state.joints[5] = 4.0;
  const auto observed = monitor.Observe(state, 1.1);
  EXPECT_EQ(observed.result.code, MotionErrorCode::kRobotError);
}

TEST(ArrivalMonitorTest, DoesNotApplyAnApplicationJ6HardLimit) {
  Joint6 target{};
  target[5] = 190.0 * kPi / 180.0;
  ArrivalLimits limits = SafeLimits();
  limits.stable_samples = 1;
  ArrivalMonitor monitor(ArrivalTarget::Joint(target), limits);
  RobotStateSnapshot state = StateAt(1.0);
  state.joints = target;
  const auto observed = monitor.Observe(state, 1.1);
  EXPECT_EQ(observed.state, WaitState::kArrived);
  EXPECT_TRUE(observed.result.ok);
}

TEST(ArrivalMonitorTest, CartesianPositionMatchDoesNotHideOrientationError) {
  Pose6 target{100.0, 200.0, 300.0, kPi - 0.01, 0.2, -0.3};
  ArrivalTarget arrival = ArrivalTarget::Cartesian(target);
  arrival.position_tolerance_mm = 0.5;
  arrival.orientation_tolerance_rad = 0.02;
  ArrivalMonitor monitor(arrival, SafeLimits());
  RobotStateSnapshot state = StateAt(1.0);
  state.pose = target;
  state.pose[3] = kPi - 0.2;

  EXPECT_EQ(monitor.Observe(state, 1.1).state, WaitState::kWaiting);
}

TEST(ArrivalMonitorTest, WrapsCartesianOrientationAcrossPi) {
  Pose6 target{100.0, 200.0, 300.0, -kPi + 0.01, 0.0, 0.0};
  ArrivalTarget arrival = ArrivalTarget::Cartesian(target);
  arrival.orientation_tolerance_rad = 0.03;
  arrival.position_tolerance_mm = 0.5;
  ArrivalLimits limits = SafeLimits();
  limits.stable_samples = 1;
  ArrivalMonitor monitor(arrival, limits);
  RobotStateSnapshot state = StateAt(1.0);
  state.pose = target;
  state.pose[3] = kPi - 0.01;

  EXPECT_EQ(monitor.Observe(state, 1.1).state, WaitState::kArrived);
}

TEST(ArrivalMonitorTest, UsesUnwrappedJointDifference) {
  Joint6 target{};
  target[5] = 3.0;
  ArrivalTarget arrival = ArrivalTarget::Joint(target);
  arrival.joint_tolerance_rad = 0.05;
  ArrivalLimits limits = SafeLimits();
  limits.stable_samples = 1;
  ArrivalMonitor monitor(arrival, limits);
  RobotStateSnapshot state = StateAt(1.0);
  state.joints = target;
  state.joints[5] = 3.0 - 2.0 * kPi;

  EXPECT_EQ(monitor.Observe(state, 1.1).state, WaitState::kWaiting);
}

TEST(ArrivalMonitorTest, FailsWhenFeedbackContainsNonFiniteJoint) {
  ArrivalLimits limits = SafeLimits();
  limits.stable_samples = 1;
  ArrivalMonitor monitor(ArrivalTarget::Joint(Joint6{}), limits);
  RobotStateSnapshot state = StateAt(1.0);
  state.joints[0] = std::numeric_limits<double>::quiet_NaN();

  const auto observed = monitor.Observe(state, 1.1);
  EXPECT_EQ(observed.state, WaitState::kFailed);
  EXPECT_EQ(observed.result.code, MotionErrorCode::kUnsafeState);
}

TEST(ArrivalMonitorTest, DeadlineExpiresBeforeAcceptingTarget) {
  ArrivalLimits limits = SafeLimits();
  limits.deadline_sec = 2.0;
  ArrivalMonitor monitor(ArrivalTarget::Joint(Joint6{}), limits);
  const auto observed = monitor.Observe(StateAt(2.0), 2.0);
  EXPECT_EQ(observed.state, WaitState::kFailed);
  EXPECT_EQ(observed.result.code, MotionErrorCode::kTimeout);
}

TEST(ArrivalMonitorTest, DoesNotAcceptSingleLuckySample) {
  Joint6 target{0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  ArrivalTarget arrival = ArrivalTarget::Joint(target);
  arrival.joint_tolerance_rad = 0.01;
  ArrivalMonitor monitor(arrival, SafeLimits());
  RobotStateSnapshot on_target = StateAt(1.0);
  on_target.joints = target;

  EXPECT_EQ(monitor.Observe(on_target, 1.0).state, WaitState::kWaiting);
  on_target.received_at_sec = 1.1;
  EXPECT_EQ(monitor.Observe(on_target, 1.1).state, WaitState::kWaiting);
  on_target.received_at_sec = 1.2;
  const auto arrived = monitor.Observe(on_target, 1.2);
  EXPECT_EQ(arrived.state, WaitState::kArrived);
  EXPECT_TRUE(arrived.result.ok);
}

TEST(ArrivalMonitorTest, JointTargetCannotArriveWhileControllerIsMoving) {
  ArrivalLimits limits = SafeLimits();
  limits.stable_samples = 1;
  ArrivalMonitor monitor(ArrivalTarget::Joint(Joint6{}), limits);
  RobotStateSnapshot moving = StateAt(1.0);
  moving.state = 1;

  EXPECT_EQ(monitor.Observe(moving, 1.0).state, WaitState::kWaiting);

  RobotStateSnapshot idle = moving;
  idle.state = 2;
  idle.received_at_sec = 1.1;
  EXPECT_EQ(monitor.Observe(idle, 1.1).state, WaitState::kArrived);
}

TEST(ArrivalMonitorTest, DoesNotCountTheSameFeedbackFrameMoreThanOnce) {
  ArrivalLimits limits = SafeLimits();
  ArrivalMonitor monitor(ArrivalTarget::Joint(Joint6{}), limits);
  const RobotStateSnapshot on_target = StateAt(1.0);

  EXPECT_EQ(monitor.Observe(on_target, 1.0).state, WaitState::kWaiting);
  EXPECT_EQ(monitor.Observe(on_target, 1.1).state, WaitState::kWaiting);
  EXPECT_EQ(monitor.Observe(on_target, 1.2).state, WaitState::kWaiting);
}

TEST(ArrivalMonitorTest, DoesNotCountFeedbackCapturedBeforeCommandAcceptance) {
  ArrivalLimits limits = SafeLimits();
  limits.stable_samples = 1;
  limits.feedback_after_sec = 2.0;
  ArrivalMonitor monitor(ArrivalTarget::Joint(Joint6{}), limits);

  EXPECT_EQ(monitor.Observe(StateAt(2.0), 2.1).state, WaitState::kWaiting);
  EXPECT_EQ(monitor.Observe(StateAt(2.01), 2.1).state, WaitState::kArrived);
}

TEST(ArrivalMonitorTest, OutOfToleranceSampleResetsStabilityCount) {
  ArrivalTarget arrival = ArrivalTarget::Joint(Joint6{});
  arrival.joint_tolerance_rad = 0.01;
  ArrivalMonitor monitor(arrival, SafeLimits());
  RobotStateSnapshot state = StateAt(1.0);
  EXPECT_EQ(monitor.Observe(state, 1.0).state, WaitState::kWaiting);
  state.received_at_sec = 1.1;
  state.joints[0] = 0.1;
  EXPECT_EQ(monitor.Observe(state, 1.1).state, WaitState::kWaiting);
  state.joints[0] = 0.0;
  state.received_at_sec = 1.2;
  EXPECT_EQ(monitor.Observe(state, 1.2).state, WaitState::kWaiting);
}

TEST(ArrivalMonitorTest, TerminalResultNeverChanges) {
  ArrivalLimits limits = SafeLimits();
  limits.stable_samples = 1;
  ArrivalMonitor monitor(ArrivalTarget::Joint(Joint6{}), limits);
  const auto arrived = monitor.Observe(StateAt(1.0), 1.0);
  ASSERT_EQ(arrived.state, WaitState::kArrived);

  RobotStateSnapshot error = StateAt(1.1);
  error.error = 1;
  const auto repeated = monitor.Observe(error, 1.1);
  EXPECT_EQ(repeated.state, WaitState::kArrived);
  EXPECT_EQ(repeated.result.code, MotionErrorCode::kNone);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
