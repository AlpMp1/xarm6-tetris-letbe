#pragma once

#include <functional>
#include <string>
#include <vector>

#include <xarm_msgs/CheckJointPath.h>
#include <xarm_msgs/Move.h>
#include <xarm_msgs/SolveFK.h>
#include <xarm_msgs/SolveIK.h>

#include "letbe/motion_result.h"
#include "letbe/robot_state_snapshot.h"

namespace letbe {

struct IkResult {
  bool ok = false;
  int controller_ret = 0;
  Joint6 joints{};
  std::string message;
};

struct FkResult {
  bool ok = false;
  int controller_ret = 0;
  Pose6 pose{};
  std::string message;
};

struct PathCheckResult {
  bool ok = false;
  int controller_ret = 0;
  int failing_index = -1;
  int only_check_result = 0;
  std::string message;
};

struct XarmPlanningCalls {
  std::function<bool(xarm_msgs::SolveIK*)> solve_ik;
  std::function<bool(xarm_msgs::SolveFK*)> solve_fk;
  std::function<bool(xarm_msgs::CheckJointPath*)> check_joint_path;
  std::function<bool(xarm_msgs::Move*)> move_joint_blended;
  std::function<bool(xarm_msgs::Move*)> move_line_blended;
  // Must request the controller's STOP state (set_state=4). This callback is
  // deliberately separate from suction control: a carried block stays held.
  std::function<bool()> stop_motion;
  std::function<RobotStateSnapshot()> read_state;
  std::function<double()> now_sec;
  std::function<void(double)> sleep_sec;
  std::function<bool()> keep_running;
};

struct XarmPlanningOptions {
  double feedback_timeout_sec = 1.0;
  double poll_interval_sec = 0.02;
  int stable_samples = 3;
};

struct BlendedMotionParameters {
  double joint_speed_deg_s = 80.0;
  double joint_acc_deg_s2 = 180.0;
  double cartesian_speed_mm_s = 380.0;
  double cartesian_acc_mm_s2 = 1100.0;
  double first_radius_mm = 10.0;
  double timeout_sec = 12.0;
  double position_tolerance_mm = 1.0;
  bool prior_motion_queued = false;
};

struct BlendedExecutionResult {
  MotionResult motion;
  // True only when the controller explicitly rejected the first command before
  // accepting any motion. Transport failures are submission-unknown and false.
  bool safe_to_fallback = false;
};

class XarmPlanningClient {
 public:
  XarmPlanningClient(XarmPlanningCalls calls, XarmPlanningOptions options);

  IkResult SolvePose(const Pose6& pose) const;
  FkResult SolveJoints(const Joint6& joints) const;
  PathCheckResult CheckJointPath(const std::vector<Joint6>& waypoints,
                                 double speed_rad_s,
                                 double acc_rad_s2) const;

  BlendedExecutionResult MoveJointToCartesianBlend(
      const Joint6& joint_target, const Pose6& contact_target,
      const BlendedMotionParameters& parameters) const;
  MotionResult MoveCartesianToCartesianBlend(
      const Pose6& approach_target, const Pose6& contact_target,
      const BlendedMotionParameters& parameters) const;

 private:
  MotionResult WaitForCartesianTarget(
      const Pose6& target, const BlendedMotionParameters& parameters,
      double command_started_at) const;
  MotionResult StopAfterSubmittedFailure(MotionResult failure) const;

  XarmPlanningCalls calls_;
  XarmPlanningOptions options_;
};

}  // namespace letbe
