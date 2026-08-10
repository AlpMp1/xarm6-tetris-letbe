#pragma once

#include <cstddef>
#include <functional>
#include <string>
#include <vector>

#include "letbe/robot_state_snapshot.h"

namespace letbe {

struct AdaptiveJ6Options {
  double coarse_translation_mm = 120.0;
  double coarse_rotation_rad = 0.5235987755982988;
  double minimum_translation_mm = 20.0;
  double minimum_rotation_rad = 0.08726646259971647;
  double max_joint_jump_rad = 0.7853981633974483;
  double midpoint_j6_tolerance_rad = 0.08726646259971647;
  double j6_center_rad = 0.0;
  double planning_limit_rad = 2.6179938779914944;
  double hard_limit_rad = 3.14159265358979323846;
};

struct AdaptiveResolvedPoint {
  bool ok = false;
  Joint6 joints{};
  std::string reason;
};

using AdaptivePoseResolver = std::function<AdaptiveResolvedPoint(
    const Pose6& pose, const Joint6& previous_joints)>;

struct AdaptiveJ6Result {
  bool ok = false;
  std::vector<Pose6> poses;
  std::vector<Joint6> joints;
  std::size_t resolver_calls = 0;
  std::size_t ik_calls = 0;
  std::size_t fk_calls = 0;
  double maximum_absolute_j6_rad = 0.0;
  std::string reason;
};

AdaptiveJ6Result ResolveAdaptiveJ6Path(
    const Pose6& start_pose,
    const std::vector<Pose6>& waypoints,
    const Joint6& start_joints,
    const AdaptiveJ6Options& options,
    const AdaptivePoseResolver& resolver);

}  // namespace letbe
