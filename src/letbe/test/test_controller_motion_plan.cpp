#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "letbe/controller_motion_plan.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

TEST(ControllerMotionPlanTest,
     MirrorsUnwindCartesianAndJointExecutionWithoutFakeTransfer) {
  letbe::MoveServiceConfig move;
  move.up_height_mm = 130;
  move.approach_height_delta_mm = 20;
  move.pick_roll_rad = 3.14;
  move.place_roll_rad = 3.14;
  move.move_mvvelo = 380;
  move.move_mvacc = 1100;
  move.move_mvtime = 0;
  move.move_mvradii = 20;
  letbe::J6ControlConfig j6;
  j6.unwind_target_deg = 10;
  j6.unwind_speed_deg_s = 90;
  j6.unwind_acc_deg_s2 = 270;
  letbe::TransferMotionConfig transfer;
  transfer.joint_speed_deg_s = 60;
  transfer.joint_acc_deg_s2 = 180;

  letbe::J6RunTransition first;
  first.command.step_index = 4;
  first.command.pick_mm = {300, 0};
  first.command.place_mm = {400, 100};
  first.command.pick_yaw_rad = 0.1;
  first.command.place_yaw_rad = 0.2;
  first.command.use_joint_transfer = true;
  first.command.transfer_joints = {0, 1, 2, 3, 4, 0.5};
  first.unwind_before = true;
  first.planned_unwind_start_joints = {0, 0, 0, 0, 0, 0.7};
  letbe::J6RunTransition second;
  second.command.step_index = 5;
  second.command.pick_mm = {320, -20};
  second.command.place_mm = {420, 80};
  second.command.pick_yaw_rad = 0.3;
  second.command.place_yaw_rad = 0.4;
  second.command.use_joint_transfer = false;

  const letbe::ControllerMotionPlan plan = letbe::BuildControllerMotionPlan(
      {first, second}, move, j6, transfer);

  ASSERT_EQ(13u, plan.segments.size());
  EXPECT_EQ(letbe::ControllerMotionRole::kUnwind,
            plan.segments[0].role);
  EXPECT_EQ(letbe::ControllerMotionPrimitive::kJoint,
            plan.segments[0].motion.primitive);
  EXPECT_NEAR(10.0 * kPi / 180.0,
              plan.segments[0].motion.target[5], 1e-12);
  EXPECT_NEAR(90.0 * kPi / 180.0,
              plan.segments[0].motion.speed, 1e-12);

  EXPECT_EQ(letbe::ControllerMotionRole::kJointTransfer,
            plan.segments[4].role);
  EXPECT_EQ(letbe::ControllerMotionPrimitive::kJoint,
            plan.segments[4].motion.primitive);
  EXPECT_EQ(first.command.transfer_joints,
            plan.segments[4].motion.target);
  EXPECT_NEAR(60.0 * kPi / 180.0,
              plan.segments[4].motion.speed, 1e-12);
  EXPECT_EQ(4, plan.segments[4].command_step_index);

  EXPECT_EQ(letbe::ControllerMotionRole::kCartesianTransfer,
            plan.segments[10].role);
  EXPECT_EQ(letbe::ControllerMotionPrimitive::kCartesian,
            plan.segments[10].motion.primitive);
  EXPECT_EQ(5, plan.segments[10].command_step_index);
  for (std::size_t index = 0; index < plan.segments.size(); ++index) {
    if (plan.segments[index].command_step_index == 4) {
      EXPECT_FALSE(plan.segments[index].role ==
                   letbe::ControllerMotionRole::kCartesianTransfer);
    }
  }
}

TEST(ControllerMotionPlanTest,
     FallsBackOnlyTheJointTransferNamedByControllerFailure) {
  letbe::MoveServiceConfig move;
  letbe::J6ControlConfig j6;
  letbe::TransferMotionConfig transfer;
  letbe::J6RunTransition first;
  first.command.step_index = 7;
  first.command.use_joint_transfer = true;
  first.command.transfer_mode = "joint_ik";
  first.command.transfer_joints = {0, 1, 2, 3, 4, 5};
  letbe::J6RunTransition second = first;
  second.command.step_index = 8;
  std::vector<letbe::J6RunTransition> steps{first, second};
  const letbe::ControllerMotionPlan plan = letbe::BuildControllerMotionPlan(
      steps, move, j6, transfer);

  ASSERT_EQ(letbe::ControllerMotionRole::kJointTransfer,
            plan.segments[3].role);
  EXPECT_TRUE(letbe::ApplyJointTransferFallback(
      plan, 3, &steps));
  EXPECT_FALSE(steps[0].command.use_joint_transfer);
  EXPECT_TRUE(steps[0].cartesian_fallback);
  EXPECT_EQ("cartesian_fallback", steps[0].command.transfer_mode);
  EXPECT_TRUE(steps[1].command.use_joint_transfer);

  EXPECT_FALSE(letbe::ApplyJointTransferFallback(
      plan, 1, &steps));
  EXPECT_TRUE(steps[1].command.use_joint_transfer);
}

TEST(ControllerMotionPlanTest,
     DisabledContinuityKeepsConfiguredJointTransferSpeed) {
  letbe::MoveServiceConfig move;
  letbe::J6ControlConfig j6;
  j6.continuity_enabled = false;
  letbe::TransferMotionConfig transfer;
  transfer.joint_speed_deg_s = 60.0;
  transfer.joint_acc_deg_s2 = 180.0;
  letbe::J6RunTransition step;
  step.command.step_index = 3;
  step.command.use_joint_transfer = true;
  step.command.transfer_mode = "joint_ik";
  step.command.transfer_joints = {0, 1, 2, 3, 4, 0.5};

  const letbe::ControllerMotionPlan plan = letbe::BuildControllerMotionPlan(
      {step}, move, j6, transfer);

  ASSERT_EQ(6u, plan.segments.size());
  EXPECT_EQ(letbe::ControllerMotionPrimitive::kJoint,
            plan.segments[3].motion.primitive);
  EXPECT_EQ(letbe::ControllerMotionRole::kJointTransfer,
            plan.segments[3].role);
  EXPECT_NEAR(plan.segments[3].motion.speed, 60.0 * kPi / 180.0, 1e-12);
  EXPECT_NEAR(plan.segments[3].motion.acceleration,
              180.0 * kPi / 180.0, 1e-12);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
