#include "letbe/preflight_metrics.h"

#include <iomanip>
#include <sstream>

namespace letbe {

std::string FormatPreflightMetrics(const PreflightMetrics& metrics) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(3)
      << "J6 preflight timing: total=" << metrics.total_sec
      << "s, logical=" << metrics.logical_sec
      << "s, kinematic=" << metrics.kinematic_sec
      << "s, controller=" << metrics.controller_sec
      << "s, finalists=" << metrics.finalist_count
      << ", samples=" << metrics.sample_count
      << ", ik_calls=" << metrics.ik_calls
      << ", fk_calls=" << metrics.fk_calls
      << ", motion_checks=" << metrics.motion_check_calls
      << ", cartesian_checks=" << metrics.cartesian_check_calls
      << ", joint_checks=" << metrics.joint_check_calls;
  return out.str();
}

std::string FormatControllerPreflightStatus(std::size_t segment_count) {
  std::ostringstream out;
  out << "本地预检完成，控制器整轮校验中（" << segment_count << " 段）";
  return out.str();
}

}  // namespace letbe
