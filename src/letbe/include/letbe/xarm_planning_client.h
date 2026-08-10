#pragma once

#include <functional>
#include <string>
#include <vector>

#include <xarm_msgs/CheckCartesianPath.h>
#include <xarm_msgs/CheckMotionPath.h>
#include <xarm_msgs/CheckJointPath.h>
#include <xarm_msgs/Move.h>
#include <xarm_msgs/SolveFK.h>
#include <xarm_msgs/SolveIK.h>

#include "letbe/motion_result.h"
#include "letbe/robot_state_snapshot.h"

namespace letbe {

std::vector<Pose6> SampleCartesianPath(
    const Pose6& start, const std::vector<Pose6>& waypoints,
    double max_translation_mm, double max_rotation_rad);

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

enum class ControllerMotionPrimitive {
  kCartesian,
  kJoint,
};

struct ControllerMotionSegment {
  ControllerMotionPrimitive primitive =
      ControllerMotionPrimitive::kCartesian;
  std::array<double, 6> target{};
  double speed = 0.0;
  double acceleration = 0.0;
  double move_time = 0.0;
  double radius = 0.0;
};

struct XarmPlanningCalls {
  std::function<bool(xarm_msgs::SolveIK*)> solve_ik;
  std::function<bool(xarm_msgs::SolveFK*)> solve_fk;
  std::function<bool(xarm_msgs::CheckCartesianPath*)> check_cartesian_path;
  std::function<bool(xarm_msgs::CheckMotionPath*)> check_motion_path;
  std::function<bool(xarm_msgs::CheckJointPath*)> check_joint_path;
  std::function<bool(xarm_msgs::Move*)> move_joint;
  std::function<RobotStateSnapshot()> read_state;
  std::function<double()> now_sec;
  std::function<void(double)> sleep_sec;
};

struct XarmPlanningOptions {
  double feedback_timeout_sec = 1.0;
  double j6_center_rad = 0.0;
  double hard_j6_limit_rad = 3.14159265358979323846;
  double joint_tolerance_rad = 0.03490658503988659;
  double poll_interval_sec = 0.02;
  int stable_samples = 3;
};

class XarmPlanningClient {
 public:
  XarmPlanningClient(XarmPlanningCalls calls, XarmPlanningOptions options);

  IkResult SolvePose(const Pose6& pose) const;
  FkResult SolveJoints(const Joint6& joints) const;
  PathCheckResult CheckCartesianPath(const std::vector<Pose6>& poses,
                                    double speed_mm_s,
                                    double acc_mm_s2,
                                    double move_time_sec,
                                    double radius_mm) const;
  PathCheckResult CheckMotionPath(
      const std::vector<ControllerMotionSegment>& segments) const;
  PathCheckResult CheckJointPath(const std::vector<Joint6>& waypoints,
                                 double speed_rad_s,
                                 double acc_rad_s2) const;

  // Speed and acceleration come directly from the operator-facing config in
  // degrees. This is the single conversion boundary before xArm's radian API.
  MotionResult MoveJoints(const Joint6& target,
                          double speed_deg_s,
                          double acc_deg_s2,
                          double timeout_sec) const;

 private:
  XarmPlanningCalls calls_;
  XarmPlanningOptions options_;
};

}  // namespace letbe
