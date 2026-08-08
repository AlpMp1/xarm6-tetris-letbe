#include <gtest/gtest.h>

#include <limits>
#include <string>

#include "letbe/runtime_config.h"

namespace {

using letbe::AppConfig;
using letbe::ValidateRuntimeConfig;

void ExpectInvalid(const AppConfig& config, const std::string& path) {
  std::string error;
  EXPECT_FALSE(ValidateRuntimeConfig(config, &error));
  EXPECT_NE(error.find(path), std::string::npos) << error;
}

TEST(J6RuntimeConfigTest, UsesApprovedSafeDefaults) {
  const AppConfig config;

  EXPECT_TRUE(config.j6_control.safety_enabled);
  EXPECT_TRUE(config.j6_control.auto_unwind_enabled);
  EXPECT_TRUE(config.j6_control.continuity_enabled);
  EXPECT_TRUE(config.j6_control.formal_run_requires_safety);
  EXPECT_DOUBLE_EQ(config.j6_control.center_deg, 0.0);
  EXPECT_DOUBLE_EQ(config.j6_control.planning_limit_deg, 150.0);
  EXPECT_DOUBLE_EQ(config.j6_control.hard_limit_deg, 180.0);
  EXPECT_DOUBLE_EQ(config.j6_control.prediction_margin_deg, 20.0);
  EXPECT_DOUBLE_EQ(config.j6_control.unwind_target_deg, 0.0);
  EXPECT_DOUBLE_EQ(config.j6_control.unwind_speed_deg_s, 60.0);
  EXPECT_DOUBLE_EQ(config.j6_control.unwind_acc_deg_s2, 180.0);
  EXPECT_DOUBLE_EQ(config.j6_control.unwind_tolerance_deg, 3.0);
  EXPECT_DOUBLE_EQ(config.j6_control.unwind_timeout_sec, 8.0);
  EXPECT_DOUBLE_EQ(config.j6_control.feedback_timeout_sec, 1.0);

  EXPECT_FALSE(config.transfer_motion.enabled);
  EXPECT_EQ(config.transfer_motion.mode, "cartesian");
  EXPECT_TRUE(config.transfer_motion.preflight_enabled);
  EXPECT_TRUE(config.transfer_motion.fallback_before_pick);
  EXPECT_DOUBLE_EQ(config.transfer_motion.joint_speed_deg_s, 60.0);
  EXPECT_DOUBLE_EQ(config.transfer_motion.timeout_sec, 12.0);

  EXPECT_TRUE(config.robot.ip_address.empty());
  EXPECT_DOUBLE_EQ(config.robot.connect_timeout_sec, 15.0);
  EXPECT_DOUBLE_EQ(config.robot.state_freshness_sec, 1.0);
}

TEST(J6RuntimeConfigTest, RejectsPlanningLimitAtHardLimit) {
  AppConfig config;
  config.j6_control.planning_limit_deg = 180.0;
  ExpectInvalid(config, "j6_control/planning_limit_deg");
}

TEST(J6RuntimeConfigTest, RejectsHardLimitAboveOneTurn) {
  AppConfig config;
  config.j6_control.hard_limit_deg = 360.1;
  ExpectInvalid(config, "j6_control/hard_limit_deg");
}

TEST(J6RuntimeConfigTest, RejectsNonPositivePredictionMargin) {
  AppConfig config;
  config.j6_control.prediction_margin_deg = 0.0;
  ExpectInvalid(config, "j6_control/prediction_margin_deg");
}

TEST(J6RuntimeConfigTest, RejectsPredictionMarginOutsideRemainingCorridor) {
  AppConfig config;
  config.j6_control.prediction_margin_deg = 30.1;
  ExpectInvalid(config, "j6_control/prediction_margin_deg");
}

TEST(J6RuntimeConfigTest, RejectsUnwindTargetAtPlanningBoundary) {
  AppConfig config;
  config.j6_control.unwind_target_deg = 150.0;
  ExpectInvalid(config, "j6_control/unwind_target_deg");
}

TEST(J6RuntimeConfigTest, RejectsUnwindSpeedOutsideApprovedRange) {
  AppConfig too_slow;
  too_slow.j6_control.unwind_speed_deg_s = 19.9;
  ExpectInvalid(too_slow, "j6_control/unwind_speed_deg_s");

  AppConfig too_fast;
  too_fast.j6_control.unwind_speed_deg_s = 120.1;
  ExpectInvalid(too_fast, "j6_control/unwind_speed_deg_s");
}

TEST(J6RuntimeConfigTest, RejectsFormalMotionWhenSafetyIsDisabled) {
  AppConfig config;
  config.execution.dry_run = false;
  config.j6_control.safety_enabled = false;
  ExpectInvalid(config, "j6_control/safety_enabled");
}

TEST(J6RuntimeConfigTest, AllowsDryRunWithSafetyDisabled) {
  AppConfig config;
  config.execution.dry_run = true;
  config.j6_control.safety_enabled = false;
  std::string error;
  EXPECT_TRUE(ValidateRuntimeConfig(config, &error)) << error;
}

TEST(J6RuntimeConfigTest, RejectsUnknownTransferMode) {
  AppConfig config;
  config.transfer_motion.mode = "move_line_with_j6";
  ExpectInvalid(config, "transfer_motion/mode");
}

TEST(J6RuntimeConfigTest, RejectsNonPositiveTransferTimeout) {
  AppConfig config;
  config.transfer_motion.timeout_sec = 0.0;
  ExpectInvalid(config, "transfer_motion/timeout_sec");
}

TEST(J6RuntimeConfigTest, RejectsNonFiniteJ6AndTransferValues) {
  AppConfig invalid_j6;
  invalid_j6.j6_control.cartesian_sample_translation_mm =
      std::numeric_limits<double>::quiet_NaN();
  ExpectInvalid(invalid_j6,
                "j6_control/cartesian_sample_translation_mm");

  AppConfig invalid_transfer;
  invalid_transfer.transfer_motion.max_joint_jump_deg =
      std::numeric_limits<double>::infinity();
  ExpectInvalid(invalid_transfer, "transfer_motion/max_joint_jump_deg");
}

TEST(J6RuntimeConfigTest, RejectsNonPositiveRobotTiming) {
  AppConfig invalid_connect_timeout;
  invalid_connect_timeout.robot.connect_timeout_sec = 0.0;
  ExpectInvalid(invalid_connect_timeout, "robot/connect_timeout_sec");

  AppConfig invalid_freshness;
  invalid_freshness.robot.state_freshness_sec = -1.0;
  ExpectInvalid(invalid_freshness, "robot/state_freshness_sec");
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
