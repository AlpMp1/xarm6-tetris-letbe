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

}  // namespace

WristBranchResult ResolveContinuousWristBranch(
    const Joint6& previous_joints, const Joint6& raw_joints,
    const Pose6& target_pose, double max_joint_jump_rad,
    const ForwardPoseSolver& solve_fk) {
  WristBranchResult result;
  result.joints = raw_joints;

  if (!AllFinite(previous_joints) || !AllFinite(raw_joints) ||
      !AllFinite(target_pose) || !std::isfinite(max_joint_jump_rad) ||
      max_joint_jump_rad <= 0.0) {
    result.reason = "wrist branch inputs must be finite and jump limit positive";
    return result;
  }

  bool j4_flipped = false;
  for (std::size_t index = 0; index < 5; ++index) {
    const double delta = std::abs(raw_joints[index] - previous_joints[index]);
    if (index == 3 && delta > max_joint_jump_rad) {
      j4_flipped = true;
    }
  }

  if (!j4_flipped) {
    for (std::size_t index = 0; index < 5; ++index) {
      const double delta =
          std::abs(raw_joints[index] - previous_joints[index]);
      if (delta > max_joint_jump_rad) {
        result.reason =
            JointJumpReason(index, delta, max_joint_jump_rad);
        return result;
      }
    }
    result.joints[5] = UnwrapNear(previous_joints[5], raw_joints[5]);
    result.ok = true;
    result.reason = "IK branch is continuous";
    return result;
  }

  Joint6 candidate = raw_joints;
  candidate[3] = UnwrapNear(previous_joints[3], raw_joints[3] + kPi);
  candidate[4] = -raw_joints[4];
  candidate[5] = UnwrapNear(previous_joints[5], raw_joints[5] + kPi);

  for (std::size_t index = 0; index < 5; ++index) {
    const double delta =
        std::abs(candidate[index] - previous_joints[index]);
    if (delta > max_joint_jump_rad) {
      result.reason = JointJumpReason(index, delta, max_joint_jump_rad);
      return result;
    }
  }

  if (!solve_fk) {
    result.reason = "controller FK solver is unavailable";
    return result;
  }
  const ForwardPoseCheck fk = solve_fk(candidate);
  if (!fk.ok) {
    result.reason = fk.reason.empty() ? "controller FK failed" : fk.reason;
    return result;
  }
  if (!AllFinite(fk.pose)) {
    result.reason = "controller FK returned a non-finite pose";
    return result;
  }

  for (std::size_t index = 0; index < 3; ++index) {
    result.max_position_error_mm =
        std::max(result.max_position_error_mm,
                 std::abs(fk.pose[index] - target_pose[index]));
  }
  for (std::size_t index = 3; index < 6; ++index) {
    result.max_orientation_error_rad =
        std::max(result.max_orientation_error_rad,
                 WrappedDistance(fk.pose[index], target_pose[index]));
  }

  if (result.max_position_error_mm > kMaxFkPositionErrorMm ||
      result.max_orientation_error_rad > kMaxFkOrientationErrorRad) {
    std::ostringstream stream;
    stream << "controller FK mismatch: position="
           << result.max_position_error_mm << "mm, orientation="
           << result.max_orientation_error_rad * 180.0 / kPi << "deg";
    result.reason = stream.str();
    return result;
  }

  result.ok = true;
  result.repaired = true;
  result.joints = candidate;
  result.reason = "controller FK proved the equivalent wrist branch";
  return result;
}

}  // namespace letbe
