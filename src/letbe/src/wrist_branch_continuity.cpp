#include "letbe/wrist_branch_continuity.h"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "letbe/j6_safety_planner.h"

namespace letbe {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMaxFkPositionErrorMm = 0.5;
constexpr double kMaxFkOrientationErrorRad = 0.5 * kPi / 180.0;

template <typename Values>
bool AllFinite(const Values& values) {
  return std::all_of(values.begin(), values.end(),
                     [](double value) { return std::isfinite(value); });
}

double WrappedDistance(double lhs, double rhs) {
  const double delta = lhs - rhs;
  return std::abs(std::atan2(std::sin(delta), std::cos(delta)));
}

std::string JointJumpReason(std::size_t index, double delta_rad,
                            double maximum_rad) {
  std::ostringstream stream;
  stream << "IK branch jumps at J" << (index + 1) << " ("
         << delta_rad * 180.0 / kPi << "deg > "
         << maximum_rad * 180.0 / kPi << "deg)";
  return stream.str();
}

bool IsContinuous(const Joint6& previous, const Joint6& candidate,
                  double maximum_jump, std::string* reason) {
  for (std::size_t index = 0; index < 5; ++index) {
    const double delta = std::abs(candidate[index] - previous[index]);
    if (delta > maximum_jump) {
      if (reason != nullptr) {
        *reason = JointJumpReason(index, delta, maximum_jump);
      }
      return false;
    }
  }
  return true;
}

bool VerifyForwardPose(const Joint6& candidate, const Pose6& target_pose,
                       const ForwardPoseSolver& solve_fk,
                       WristBranchResult* result) {
  if (!solve_fk) {
    result->reason = "controller FK solver is unavailable";
    return false;
  }
  const ForwardPoseCheck fk = solve_fk(candidate);
  if (!fk.ok) {
    result->reason =
        fk.reason.empty() ? "controller FK failed" : fk.reason;
    return false;
  }
  if (!AllFinite(fk.pose)) {
    result->reason = "controller FK returned a non-finite pose";
    return false;
  }

  for (std::size_t index = 0; index < 3; ++index) {
    result->max_position_error_mm =
        std::max(result->max_position_error_mm,
                 std::abs(fk.pose[index] - target_pose[index]));
  }
  for (std::size_t index = 3; index < 6; ++index) {
    result->max_orientation_error_rad =
        std::max(result->max_orientation_error_rad,
                 WrappedDistance(fk.pose[index], target_pose[index]));
  }

  if (result->max_position_error_mm > kMaxFkPositionErrorMm ||
      result->max_orientation_error_rad > kMaxFkOrientationErrorRad) {
    std::ostringstream stream;
    stream << "controller FK mismatch: position="
           << result->max_position_error_mm << "mm, orientation="
           << result->max_orientation_error_rad * 180.0 / kPi << "deg";
    result->reason = stream.str();
    return false;
  }
  return true;
}

}  // namespace

WristBranchResult ResolveContinuousWristBranch(
    const Joint6& previous_joints, const Joint6& raw_joints,
    const Pose6& target_pose, double max_joint_jump_rad,
    std::size_t max_ik_attempts, const InverseJointSolver& retry_ik,
    const ForwardPoseSolver& solve_fk,
    const JointCandidateValidator& validate_candidate) {
  WristBranchResult result;
  result.joints = raw_joints;

  if (!AllFinite(previous_joints) || !AllFinite(raw_joints) ||
      !AllFinite(target_pose) || !std::isfinite(max_joint_jump_rad) ||
      max_joint_jump_rad <= 0.0 || max_ik_attempts == 0) {
    result.reason =
        "branch inputs must be finite, jump limit positive, and attempts nonzero";
    return result;
  }

  Joint6 candidate = raw_joints;
  candidate[5] = UnwrapNear(previous_joints[5], raw_joints[5]);
  std::string last_reason;
  if (IsContinuous(previous_joints, candidate, max_joint_jump_rad,
                   &last_reason) &&
      (!validate_candidate || validate_candidate(candidate, &last_reason))) {
    result.joints = candidate;
    result.ok = true;
    result.reason = "IK branch is continuous";
    return result;
  }

  if (max_ik_attempts > 1 && !retry_ik) {
    result.reason = "controller IK retry solver is unavailable";
    return result;
  }

  for (std::size_t attempt = 1; attempt < max_ik_attempts; ++attempt) {
    const InverseJointCheck retry = retry_ik();
    if (!retry.ok) {
      last_reason = retry.reason.empty() ? "controller IK retry failed"
                                         : retry.reason;
      continue;
    }
    if (!AllFinite(retry.joints)) {
      last_reason = "controller IK retry returned non-finite joints";
      continue;
    }
    candidate = retry.joints;
    candidate[5] = UnwrapNear(previous_joints[5], retry.joints[5]);
    if (!IsContinuous(previous_joints, candidate, max_joint_jump_rad,
                      &last_reason)) {
      continue;
    }
    if (validate_candidate && !validate_candidate(candidate, &last_reason)) {
      continue;
    }
    if (!VerifyForwardPose(candidate, target_pose, solve_fk, &result)) {
      return result;
    }

    result.ok = true;
    result.repaired = true;
    result.joints = candidate;
    result.reason = "controller IK retry found an FK-proven continuous branch";
    return result;
  }

  std::ostringstream stream;
  stream << last_reason << " after " << max_ik_attempts << " attempts";
  result.reason = stream.str();
  return result;
}

}  // namespace letbe
