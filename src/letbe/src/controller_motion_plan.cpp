#include "letbe/controller_motion_plan.h"

#include <algorithm>
#include <array>

#include "letbe/pick_place_waypoints.h"

namespace letbe {
namespace {

constexpr double kPi = 3.14159265358979323846;

double DegreesToRadians(double degrees) {
  return degrees * kPi / 180.0;
}

ControllerMotionPlanSegment CartesianSegment(
    const Pose6& pose, ControllerMotionRole role, int step_index,
    const MoveServiceConfig& config) {
  ControllerMotionPlanSegment segment;
  segment.motion.primitive = ControllerMotionPrimitive::kCartesian;
  segment.motion.target = pose;
  segment.motion.speed = config.move_mvvelo;
  segment.motion.acceleration = config.move_mvacc;
  segment.motion.move_time = config.move_mvtime;
  segment.motion.radius = config.move_mvradii;
  segment.role = role;
  segment.command_step_index = step_index;
  return segment;
}

ControllerMotionPlanSegment JointSegment(
    const Joint6& joints, ControllerMotionRole role, int step_index,
    double speed_deg_s, double acceleration_deg_s2) {
  ControllerMotionPlanSegment segment;
  segment.motion.primitive = ControllerMotionPrimitive::kJoint;
  segment.motion.target = joints;
  segment.motion.speed = DegreesToRadians(speed_deg_s);
  segment.motion.acceleration = DegreesToRadians(acceleration_deg_s2);
  segment.role = role;
  segment.command_step_index = step_index;
  return segment;
}

}  // namespace

ControllerMotionPlan BuildControllerMotionPlan(
    const std::vector<J6RunTransition>& steps,
    const MoveServiceConfig& move_config,
    const J6ControlConfig& j6_config,
    const TransferMotionConfig& transfer_config) {
  ControllerMotionPlan plan;
  plan.segments.reserve(steps.size() * 7);
  for (const J6RunTransition& step : steps) {
    const int step_index = step.command.step_index;
    if (step.unwind_before) {
      Joint6 unwind_target = step.planned_unwind_start_joints;
      unwind_target[5] = DegreesToRadians(j6_config.unwind_target_deg);
      plan.segments.push_back(JointSegment(
          unwind_target, ControllerMotionRole::kUnwind, step_index,
          j6_config.unwind_speed_deg_s, j6_config.unwind_acc_deg_s2));
    }

    const std::array<Pose6, 6> waypoints = BuildPickPlaceWaypoints(
        move_config, step.command.pick_mm, step.command.place_mm,
        step.command.pick_yaw_rad, step.command.place_yaw_rad);
    for (std::size_t index = 0; index < 3; ++index) {
      plan.segments.push_back(CartesianSegment(
          waypoints[index], ControllerMotionRole::kCartesian, step_index,
          move_config));
    }
    if (step.command.use_joint_transfer) {
      plan.segments.push_back(JointSegment(
          step.command.transfer_joints,
          ControllerMotionRole::kJointTransfer, step_index,
          transfer_config.joint_speed_deg_s,
          transfer_config.joint_acc_deg_s2));
    } else {
      plan.segments.push_back(CartesianSegment(
          waypoints[3], ControllerMotionRole::kCartesianTransfer,
          step_index, move_config));
    }
    for (std::size_t index = 4; index < waypoints.size(); ++index) {
      plan.segments.push_back(CartesianSegment(
          waypoints[index], ControllerMotionRole::kCartesian, step_index,
          move_config));
    }
  }
  return plan;
}

bool ApplyJointTransferFallback(
    const ControllerMotionPlan& plan, std::size_t failed_segment_index,
    std::vector<J6RunTransition>* steps) {
  if (steps == nullptr || failed_segment_index >= plan.segments.size()) {
    return false;
  }
  const ControllerMotionPlanSegment& failed =
      plan.segments[failed_segment_index];
  if (failed.role != ControllerMotionRole::kJointTransfer) {
    return false;
  }
  const auto step = std::find_if(
      steps->begin(), steps->end(),
      [&failed](const J6RunTransition& candidate) {
        return candidate.command.step_index == failed.command_step_index;
      });
  if (step == steps->end() || !step->command.use_joint_transfer) {
    return false;
  }
  step->command.use_joint_transfer = false;
  step->command.transfer_mode = "cartesian_fallback";
  step->cartesian_fallback = true;
  return true;
}

}  // namespace letbe
