#pragma once

#include <cstddef>
#include <vector>

#include "letbe/types.h"

namespace letbe {

struct YawRunOption {
  std::size_t semantic_index = 0;
  double pick_yaw_rad = 0.0;
  double place_yaw_rad = 0.0;
  double equivalence_delta_rad = 0.0;
};

struct YawRunPlan {
  std::vector<YawRunOption> steps;
  double maximum_proxy_abs_rad = 0.0;
  double total_rotation_rad = 0.0;
  std::vector<std::size_t> stable_indices;
};

std::vector<YawRunPlan> SearchYawRuns(
    const std::vector<RobotCommand>& commands,
    double initial_yaw_rad,
    bool continuity_enabled,
    std::size_t max_plans,
    std::size_t beam_width);

}  // namespace letbe
