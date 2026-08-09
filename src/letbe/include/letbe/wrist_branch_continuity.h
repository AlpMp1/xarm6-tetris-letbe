#pragma once

#include <functional>
#include <string>

#include "letbe/robot_state_snapshot.h"

namespace letbe {

struct ForwardPoseCheck {
  bool ok = false;
  Pose6 pose{};
  std::string reason;
};

using ForwardPoseSolver =
    std::function<ForwardPoseCheck(const Joint6& joints)>;

struct WristBranchResult {
  bool ok = false;
  bool repaired = false;
  Joint6 joints{};
  double max_position_error_mm = 0.0;
  double max_orientation_error_rad = 0.0;
  std::string reason;
};

// Keeps an IK sample on the previous wrist branch. A J4 flip is repaired only
// when the controller's own FK proves that the equivalent wrist angles still
// describe the requested Cartesian pose.
WristBranchResult ResolveContinuousWristBranch(
    const Joint6& previous_joints, const Joint6& raw_joints,
    const Pose6& target_pose, double max_joint_jump_rad,
    const ForwardPoseSolver& solve_fk);

}  // namespace letbe
