#pragma once

#include <cstddef>
#include <functional>
#include <string>
#include <vector>

#include "letbe/robot_state_snapshot.h"
#include "letbe/types.h"

namespace letbe {

struct J6RunSearchState {
  std::size_t next_step = 0;
  Pose6 pose{};
  Joint6 joints{};
  std::size_t unwind_count = 0;
  std::size_t cartesian_fallback_count = 0;
  double maximum_absolute_j6_rad = 0.0;
  double total_j6_travel_rad = 0.0;
  double total_joint_travel_rad = 0.0;
};

struct J6RunTransition {
  RobotCommand command;
  Joint6 planned_unwind_start_joints{};
  Joint6 planned_start_joints{};
  Pose6 final_pose{};
  Joint6 final_joints{};
  std::vector<Joint6> checked_path;
  bool unwind_before = false;
  bool cartesian_fallback = false;
  std::size_t semantic_index = 0;
  double maximum_absolute_j6_rad = 0.0;
  double j6_travel_rad = 0.0;
  double joint_travel_rad = 0.0;
};

bool FrozenStartRequiresRecheck(const Joint6& planned_start,
                                const Joint6& live_start,
                                double tolerance_rad);

struct J6RunExpansion {
  std::vector<J6RunTransition> transitions;
  std::vector<std::string> rejection_reasons;
};

using J6RunTransitionExpander = std::function<J6RunExpansion(
    std::size_t step_index, const J6RunSearchState& state)>;

using J6RunProgressCallback = std::function<void(
    std::size_t completed_steps, std::size_t command_count,
    std::size_t expanded_states)>;

struct FrozenJ6RunPlan {
  bool ok = false;
  std::vector<J6RunTransition> steps;
  J6RunSearchState final_state;
  std::size_t deepest_step = 0;
  std::size_t expanded_states = 0;
  std::string reason;
};

FrozenJ6RunPlan SearchJ6Run(
    const Pose6& initial_pose, const Joint6& initial_joints,
    std::size_t command_count, std::size_t beam_width,
    const J6RunTransitionExpander& expand,
    const J6RunProgressCallback& progress = {});

}  // namespace letbe
