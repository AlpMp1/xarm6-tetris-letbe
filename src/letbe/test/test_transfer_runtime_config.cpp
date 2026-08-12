#include <gtest/gtest.h>

#include <limits>
#include <string>

#include "letbe/runtime_config.h"

namespace {

void ExpectInvalid(const letbe::AppConfig& config, const std::string& path) {
  std::string error;
  EXPECT_FALSE(letbe::ValidateRuntimeConfig(config, &error));
  EXPECT_NE(error.find(path), std::string::npos) << error;
}

TEST(TransferRuntimeConfigTest, UsesBoundedFastTransferDefaults) {
  const letbe::AppConfig config;
  EXPECT_FALSE(config.transfer_motion.enabled);
  EXPECT_EQ(config.transfer_motion.preparation_ik_attempts, 3);
  EXPECT_DOUBLE_EQ(config.transfer_motion.joint_speed_deg_s, 80.0);
  EXPECT_DOUBLE_EQ(config.transfer_motion.joint_acc_deg_s2, 180.0);
  EXPECT_DOUBLE_EQ(config.transfer_motion.blend_radius_mm, 10.0);
  EXPECT_DOUBLE_EQ(config.transfer_motion.timeout_sec, 12.0);
  EXPECT_DOUBLE_EQ(config.transfer_motion.max_other_joint_jump_deg, 120.0);
  EXPECT_DOUBLE_EQ(config.transfer_motion.max_j6_jump_deg, 180.0);
  EXPECT_DOUBLE_EQ(config.move_service.feedback_timeout_sec, 1.0);
  EXPECT_TRUE(config.move_service.pipelined_execution_enabled);
}

TEST(TransferRuntimeConfigTest, RejectsPreparationAttemptsOutsideOneToFive) {
  letbe::AppConfig none;
  none.transfer_motion.preparation_ik_attempts = 0;
  ExpectInvalid(none, "transfer_motion/preparation_ik_attempts");

  letbe::AppConfig too_many;
  too_many.transfer_motion.preparation_ik_attempts = 6;
  ExpectInvalid(too_many, "transfer_motion/preparation_ik_attempts");
}

TEST(TransferRuntimeConfigTest, RejectsSpeedAboveXarmLimit) {
  letbe::AppConfig config;
  config.transfer_motion.joint_speed_deg_s = 120.1;
  ExpectInvalid(config, "transfer_motion/joint_speed_deg_s");
}

TEST(TransferRuntimeConfigTest, AcceptsMaximumTransferSpeed) {
  letbe::AppConfig config;
  config.transfer_motion.joint_speed_deg_s = 120.0;
  std::string error;
  EXPECT_TRUE(letbe::ValidateRuntimeConfig(config, &error)) << error;
}

TEST(TransferRuntimeConfigTest, AcceptsBlendRadiusBoundary) {
  for (const double radius : {0.0, 25.0}) {
    letbe::AppConfig config;
    config.transfer_motion.blend_radius_mm = radius;
    std::string error;
    EXPECT_TRUE(letbe::ValidateRuntimeConfig(config, &error)) << error;
  }
}

TEST(TransferRuntimeConfigTest, RejectsBlendRadiusOutsideZeroToTwentyFive) {
  letbe::AppConfig negative;
  negative.transfer_motion.blend_radius_mm = -0.1;
  ExpectInvalid(negative, "transfer_motion/blend_radius_mm");

  letbe::AppConfig too_large;
  too_large.transfer_motion.blend_radius_mm = 25.1;
  ExpectInvalid(too_large, "transfer_motion/blend_radius_mm");
}

TEST(TransferRuntimeConfigTest, RejectsJ6JumpAboveHalfTurn) {
  letbe::AppConfig config;
  config.transfer_motion.max_j6_jump_deg = 180.1;
  ExpectInvalid(config, "transfer_motion/max_j6_jump_deg");
}

TEST(TransferRuntimeConfigTest, RejectsNonFiniteTransferAndFeedbackValues) {
  letbe::AppConfig transfer;
  transfer.transfer_motion.max_other_joint_jump_deg =
      std::numeric_limits<double>::infinity();
  ExpectInvalid(transfer, "transfer_motion/max_other_joint_jump_deg");

  letbe::AppConfig feedback;
  feedback.move_service.feedback_timeout_sec =
      std::numeric_limits<double>::quiet_NaN();
  ExpectInvalid(feedback, "move_service/feedback_timeout_sec");
}

TEST(TransferRuntimeConfigTest, RejectsNonPositiveRobotTiming) {
  letbe::AppConfig connect_timeout;
  connect_timeout.robot.connect_timeout_sec = 0.0;
  ExpectInvalid(connect_timeout, "robot/connect_timeout_sec");

  letbe::AppConfig freshness;
  freshness.robot.state_freshness_sec = -1.0;
  ExpectInvalid(freshness, "robot/state_freshness_sec");
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
