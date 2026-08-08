#pragma once

#include <array>

namespace letbe {

using Pose6 = std::array<double, 6>;
using Joint6 = std::array<double, 6>;

struct RobotStateSnapshot {
  bool available = false;
  Pose6 pose{};
  Joint6 joints{};
  int state = 0;
  int error = 0;
  double received_at_sec = 0.0;
};

}  // namespace letbe
