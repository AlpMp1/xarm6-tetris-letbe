#include "letbe/adaptive_j6_path.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

namespace letbe {
namespace {

constexpr double kPi = 3.14159265358979323846;

template <typename Values>
bool AllFinite(const Values& values) {
  return std::all_of(values.begin(), values.end(),
                     [](double value) { return std::isfinite(value); });
}

double ShortestAngle(double from, double to) {
  return std::atan2(std::sin(to - from), std::cos(to - from));
}

double NormalizeAngle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

double UnwrapNear(double reference, double angle) {
  double result = angle;
  while (result - reference > kPi) {
    result -= 2.0 * kPi;
  }
  while (result - reference < -kPi) {
    result += 2.0 * kPi;
  }
  return result;
}

Pose6 Midpoint(const Pose6& start, const Pose6& end) {
  Pose6 midpoint{};
  for (std::size_t index = 0; index < 3; ++index) {
    midpoint[index] = 0.5 * (start[index] + end[index]);
  }
  for (std::size_t index = 3; index < midpoint.size(); ++index) {
    midpoint[index] = NormalizeAngle(
        start[index] + 0.5 * ShortestAngle(start[index], end[index]));
  }
  return midpoint;
}

double TranslationDistance(const Pose6& start, const Pose6& end) {
  return std::hypot(std::hypot(end[0] - start[0], end[1] - start[1]),
                    end[2] - start[2]);
}

double RotationDistance(const Pose6& start, const Pose6& end) {
  double result = 0.0;
  for (std::size_t index = 3; index < start.size(); ++index) {
    result = std::max(result,
                      std::abs(ShortestAngle(start[index], end[index])));
  }
  return result;
}

bool JointJump(const Joint6& from, const Joint6& to, double limit) {
  for (std::size_t index = 0; index < from.size(); ++index) {
    if (std::abs(to[index] - from[index]) > limit) {
      return true;
    }
  }
  return false;
}

bool ValidOptions(const AdaptiveJ6Options& options) {
  const std::array<double, 9> values{{
      options.coarse_translation_mm, options.coarse_rotation_rad,
      options.minimum_translation_mm, options.minimum_rotation_rad,
      options.max_joint_jump_rad, options.midpoint_j6_tolerance_rad,
      options.j6_center_rad, options.planning_limit_rad,
      options.hard_limit_rad}};
  if (!AllFinite(values)) {
    return false;
  }
  return options.minimum_translation_mm > 0.0 &&
         options.minimum_rotation_rad > 0.0 &&
         options.coarse_translation_mm >= options.minimum_translation_mm &&
         options.coarse_rotation_rad >= options.minimum_rotation_rad &&
         options.max_joint_jump_rad > 0.0 &&
         options.midpoint_j6_tolerance_rad > 0.0 &&
         options.planning_limit_rad > 0.0 &&
         options.hard_limit_rad >= options.planning_limit_rad;
}

struct SegmentResolver {
  const AdaptiveJ6Options& options;
  const AdaptivePoseResolver& resolver;
  AdaptiveJ6Result* result;

  bool CheckBoundary(const Joint6& joints) {
    const double centered = std::abs(joints[5] - options.j6_center_rad);
    result->maximum_absolute_j6_rad =
        std::max(result->maximum_absolute_j6_rad, centered);
    if (centered >= options.hard_limit_rad) {
      result->reason = "path reaches the hard J6 limit";
      return false;
    }
    if (centered >= options.planning_limit_rad) {
      result->reason = "path reaches the planning J6 limit";
      return false;
    }
    return true;
  }

  std::optional<Joint6> Resolve(const Pose6& pose,
                                const Joint6& previous) {
    ++result->resolver_calls;
    ++result->ik_calls;
    AdaptiveResolvedPoint resolved = resolver(pose, previous);
    if (!resolved.ok || !AllFinite(resolved.joints)) {
      result->reason = resolved.reason.empty()
                           ? "pose resolver failed"
                           : resolved.reason;
      return std::nullopt;
    }
    resolved.joints[5] = UnwrapNear(previous[5], resolved.joints[5]);
    if (!CheckBoundary(resolved.joints)) {
      return std::nullopt;
    }
    return resolved.joints;
  }

  bool ResolveSegment(const Pose6& start_pose,
                      const Joint6& start_joints,
                      const Pose6& end_pose,
                      const std::optional<Joint6>& known_end_joints) {
    const Pose6 midpoint_pose = Midpoint(start_pose, end_pose);
    const std::optional<Joint6> midpoint_joints =
        Resolve(midpoint_pose, start_joints);
    if (!midpoint_joints) {
      return false;
    }

    std::optional<Joint6> end_joints = known_end_joints;
    if (!end_joints) {
      end_joints = Resolve(end_pose, *midpoint_joints);
      if (!end_joints) {
        return false;
      }
    }

    const double translation = TranslationDistance(start_pose, end_pose);
    const double rotation = RotationDistance(start_pose, end_pose);
    const bool branch_jump =
        JointJump(start_joints, *midpoint_joints,
                  options.max_joint_jump_rad) ||
        JointJump(*midpoint_joints, *end_joints,
                  options.max_joint_jump_rad);
    const double expected_midpoint_j6 =
        0.5 * (start_joints[5] + (*end_joints)[5]);
    const bool nonlinear_j6 =
        std::abs((*midpoint_joints)[5] - expected_midpoint_j6) >
        options.midpoint_j6_tolerance_rad;
    const bool too_coarse =
        translation > options.coarse_translation_mm ||
        rotation > options.coarse_rotation_rad;
    const bool needs_refinement = branch_jump || nonlinear_j6 || too_coarse;

    if (!needs_refinement) {
      result->poses.push_back(midpoint_pose);
      result->joints.push_back(*midpoint_joints);
      result->poses.push_back(end_pose);
      result->joints.push_back(*end_joints);
      return true;
    }

    const bool at_minimum =
        translation <= options.minimum_translation_mm &&
        rotation <= options.minimum_rotation_rad;
    if (at_minimum) {
      if (branch_jump) {
        result->reason = "joint branch jump remains at minimum granularity";
      } else if (nonlinear_j6) {
        result->reason = "nonlinear J6 midpoint remains at minimum granularity";
      } else {
        result->reason = "segment remains too coarse at minimum granularity";
      }
      return false;
    }

    if (!ResolveSegment(start_pose, start_joints, midpoint_pose,
                        midpoint_joints)) {
      return false;
    }
    return ResolveSegment(midpoint_pose, *midpoint_joints, end_pose,
                          end_joints);
  }
};

}  // namespace

AdaptiveJ6Result ResolveAdaptiveJ6Path(
    const Pose6& start_pose,
    const std::vector<Pose6>& waypoints,
    const Joint6& start_joints,
    const AdaptiveJ6Options& options,
    const AdaptivePoseResolver& resolver) {
  AdaptiveJ6Result result;
  if (!AllFinite(start_pose) || !AllFinite(start_joints) ||
      waypoints.empty() || !ValidOptions(options) || !resolver ||
      !std::all_of(waypoints.begin(), waypoints.end(), AllFinite<Pose6>)) {
    result.reason = "adaptive J6 path input is invalid";
    return result;
  }

  SegmentResolver segment_resolver{options, resolver, &result};
  if (!segment_resolver.CheckBoundary(start_joints)) {
    return result;
  }

  Pose6 segment_start_pose = start_pose;
  Joint6 segment_start_joints = start_joints;
  for (const Pose6& waypoint : waypoints) {
    if (!segment_resolver.ResolveSegment(segment_start_pose,
                                         segment_start_joints,
                                         waypoint, std::nullopt)) {
      return result;
    }
    segment_start_pose = waypoint;
    segment_start_joints = result.joints.back();
  }

  result.ok = true;
  result.reason = "adaptive J6 path is valid";
  return result;
}

}  // namespace letbe
