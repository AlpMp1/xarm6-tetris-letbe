#include <gtest/gtest.h>

#include <string>

#include "letbe/robot_connection.h"

namespace {

using letbe::RobotConnectionPhase;
using letbe::RobotConnectionSnapshot;
using letbe::RobotConnectionTracker;
using letbe::ToCString;
using letbe::ValidateIpv4Literal;

TEST(RobotConnectionPhaseTest, UsesStableApiNames) {
  EXPECT_STREQ(ToCString(RobotConnectionPhase::kStopped), "stopped");
  EXPECT_STREQ(ToCString(RobotConnectionPhase::kStarting), "starting");
  EXPECT_STREQ(ToCString(RobotConnectionPhase::kReady), "ready");
  EXPECT_STREQ(ToCString(RobotConnectionPhase::kFailed), "failed");
}

TEST(RobotIpTest, AcceptsAndNormalizesIpv4Literal) {
  std::string normalized;
  std::string error;
  EXPECT_TRUE(ValidateIpv4Literal("192.168.1.204", &normalized, &error))
      << error;
  EXPECT_EQ(normalized, "192.168.1.204");

  EXPECT_TRUE(ValidateIpv4Literal(" 192.168.1.204 ", &normalized, &error))
      << error;
  EXPECT_EQ(normalized, "192.168.1.204");
}

TEST(RobotIpTest, RejectsAnythingExceptFourDecimalOctets) {
  const std::string invalid[] = {
      "256.168.1.1",
      "192.168.1",
      "prefix192.168.1.204",
      "192.168.1.204suffix",
      "xarm.local",
      "192.168.1.204;shutdown",
      "$(touch /tmp/not_allowed)",
      "192.168.1.204\n",
      "192.168.\n1.204",
  };

  for (const std::string& input : invalid) {
    std::string normalized;
    std::string error;
    EXPECT_FALSE(ValidateIpv4Literal(input, &normalized, &error)) << input;
    EXPECT_FALSE(error.empty()) << input;
  }
}

TEST(RobotConnectionTrackerTest, RequiresNewFreshFeedbackForReady) {
  RobotConnectionTracker tracker;
  tracker.Start("192.168.1.204", 10.0, 7);

  EXPECT_EQ(tracker.Snapshot(10.1, true, 15.0, 1.0).phase,
            RobotConnectionPhase::kStarting);

  tracker.OnFeedback(7, 10.15);
  EXPECT_EQ(tracker.Snapshot(10.2, true, 15.0, 1.0).phase,
            RobotConnectionPhase::kStarting);

  tracker.OnFeedback(8, 10.2);
  const RobotConnectionSnapshot ready =
      tracker.Snapshot(10.3, true, 15.0, 1.0);
  EXPECT_EQ(ready.phase, RobotConnectionPhase::kReady);
  EXPECT_TRUE(ready.feedback_fresh);
  EXPECT_EQ(ready.feedback_generation, 8U);

  EXPECT_EQ(tracker.Snapshot(11.5, true, 15.0, 1.0).phase,
            RobotConnectionPhase::kFailed);
}

TEST(RobotConnectionTrackerTest, ReportsExitAndConnectTimeoutAsFailure) {
  RobotConnectionTracker exited;
  exited.Start("192.168.1.204", 10.0, 0);
  EXPECT_EQ(exited.Snapshot(10.1, false, 15.0, 1.0).phase,
            RobotConnectionPhase::kFailed);

  RobotConnectionTracker timed_out;
  timed_out.Start("192.168.1.204", 10.0, 0);
  EXPECT_EQ(timed_out.Snapshot(25.0, true, 15.0, 1.0).phase,
            RobotConnectionPhase::kFailed);
}

TEST(RobotConnectionTrackerTest, ConfirmationRequiresReadyAndBindsToIp) {
  RobotConnectionTracker tracker;
  tracker.Start("192.168.1.204", 10.0, 0);
  std::string error;
  EXPECT_FALSE(tracker.ConfirmCalibration(
      tracker.Snapshot(10.1, true, 15.0, 1.0), &error));

  tracker.OnFeedback(1, 10.2);
  RobotConnectionSnapshot ready =
      tracker.Snapshot(10.3, true, 15.0, 1.0);
  ASSERT_EQ(ready.phase, RobotConnectionPhase::kReady);
  ASSERT_TRUE(tracker.ConfirmCalibration(ready, &error)) << error;
  EXPECT_TRUE(tracker.Snapshot(10.4, true, 15.0, 1.0)
                  .calibration_confirmed);

  tracker.Start("192.168.1.205", 11.0, 1);
  tracker.OnFeedback(2, 11.1);
  EXPECT_FALSE(tracker.Snapshot(11.2, true, 15.0, 1.0)
                   .calibration_confirmed);

  tracker.Stop();
  EXPECT_EQ(tracker.Snapshot(11.3, false, 15.0, 1.0).phase,
            RobotConnectionPhase::kStopped);
  EXPECT_FALSE(tracker.Snapshot(11.3, false, 15.0, 1.0)
                   .calibration_confirmed);
}

TEST(RobotConnectionTrackerTest, RestartingSameIpKeepsConfirmationBinding) {
  RobotConnectionTracker tracker;
  tracker.Start("192.168.1.204", 1.0, 0);
  tracker.OnFeedback(1, 1.1);
  RobotConnectionSnapshot ready = tracker.Snapshot(1.2, true, 15.0, 1.0);
  std::string error;
  ASSERT_TRUE(tracker.ConfirmCalibration(ready, &error)) << error;

  tracker.Start("192.168.1.204", 2.0, 1);
  tracker.OnFeedback(2, 2.1);
  EXPECT_TRUE(tracker.Snapshot(2.2, true, 15.0, 1.0)
                  .calibration_confirmed);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
