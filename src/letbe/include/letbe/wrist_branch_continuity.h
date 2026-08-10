#pragma once

#include <cstddef>
#include <functional>
#include <string>

#include "letbe/robot_state_snapshot.h"

namespace letbe {

struct ForwardPoseCheck {
  bool ok = false;
  Pose6 pose{};
  std::string reason;
};

struct InverseJointCheck {
  bool ok = false;
  Joint6 joints{};
  std::string reason;
};

using InverseJointSolver = std::function<InverseJointCheck()>;
using ForwardPoseSolver =
    std::function<ForwardPoseCheck(const Joint6& joints)>;
using JointCandidateValidator =
    std::function<bool(const Joint6& joints, std::string* reason)>;

struct WristBranchResult {
  bool ok = false;
  bool repaired = false;
  Joint6 joints{};
  double max_position_error_mm = 0.0;
  double max_orientation_error_rad = 0.0;
  std::string reason;
};

// Keeps an IK sample near the previous joint branch. If the controller's
// seedless IK returns another branch, this performs a bounded number of fresh
// IK queries. It never rewrites individual joint angles algebraically. A
// retried solution is accepted only after the controller's FK proves it still
// describes the requested Cartesian pose.
WristBranchResult ResolveContinuousWristBranch(
    const Joint6& previous_joints, const Joint6& raw_joints,
    const Pose6& target_pose, double max_joint_jump_rad,
    std::size_t max_ik_attempts, const InverseJointSolver& retry_ik,
    const ForwardPoseSolver& solve_fk,
    const JointCandidateValidator& validate_candidate = {});

}  // namespace letbe
