#pragma once

#include <cstddef>
#include <string>

namespace letbe {

struct PreflightMetrics {
  double logical_sec = 0.0;
  double kinematic_sec = 0.0;
  double controller_sec = 0.0;
  double total_sec = 0.0;
  std::size_t ik_calls = 0;
  std::size_t fk_calls = 0;
  std::size_t motion_check_calls = 0;
  std::size_t cartesian_check_calls = 0;
  std::size_t joint_check_calls = 0;
  std::size_t sample_count = 0;
  std::size_t finalist_count = 0;
};

std::string FormatPreflightMetrics(const PreflightMetrics& metrics);
std::string FormatControllerPreflightStatus(std::size_t segment_count);

}  // namespace letbe
