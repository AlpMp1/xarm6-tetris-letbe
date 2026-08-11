#include "letbe/runtime_status_json.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace letbe {
namespace {

constexpr double kRadToDeg = 57.2957795130823208768;

std::string Quote(const std::string& text) {
  std::ostringstream out;
  out << '"';
  for (const char ch : text) {
    switch (ch) {
      case '\\': out << "\\\\"; break;
      case '"': out << "\\\""; break;
      case '\n': out << "\\n"; break;
      case '\r': out << "\\r"; break;
      case '\t': out << "\\t"; break;
      default: out << ch; break;
    }
  }
  out << '"';
  return out.str();
}

std::string Number(double value) {
  if (!std::isfinite(value)) {
    return "null";
  }
  std::ostringstream out;
  out << std::setprecision(12) << value;
  return out.str();
}

const char* Boolean(bool value) { return value ? "true" : "false"; }

std::string ExecutionJson(const ExecutionStatusView& view) {
  std::ostringstream out;
  out << "{\"step_index\":" << view.step_index
      << ",\"segment\":" << Quote(view.segment)
      << ",\"carrying\":" << Boolean(view.carrying)
      << ",\"selected_equivalent_deg\":"
      << Number(view.selected_equivalent_deg)
      << ",\"transfer_mode\":" << Quote(view.transfer_mode)
      << ",\"error_code\":" << Quote(view.error_code.empty()
                                                  ? "none"
                                                  : view.error_code)
      << ",\"message\":" << Quote(view.message) << "}";
  return out.str();
}

}  // namespace

std::string BuildRuntimeStatusJson(const RuntimeStatusSnapshot& snapshot) {
  const bool connected =
      snapshot.connection.phase == RobotConnectionPhase::kReady;
  const bool robot_live = snapshot.robot.available &&
                          snapshot.connection.feedback_fresh;
  const double j6_deg = robot_live
                            ? snapshot.robot.joints[5] * kRadToDeg
                            : 0.0;
  const ExecutionStatusView& active =
      snapshot.execution.segment.empty() ? snapshot.planning
                                         : snapshot.execution;
  const std::string last_error =
      !snapshot.execution.error_code.empty() &&
              snapshot.execution.error_code != "none"
          ? snapshot.execution.error_code
          : (!snapshot.planning.error_code.empty()
                 ? snapshot.planning.error_code
                 : "none");

  std::ostringstream out;
  out << "{\"connection_state\":"
      << Quote(ToCString(snapshot.connection.phase))
      << ",\"connected\":" << Boolean(connected)
      << ",\"requested_ip\":" << Quote(snapshot.connection.requested_ip)
      << ",\"feedback_fresh\":"
      << Boolean(snapshot.connection.feedback_fresh)
      << ",\"calibration_confirmed\":"
      << Boolean(snapshot.connection.calibration_confirmed)
      << ",\"robot_state_available\":"
      << Boolean(robot_live)
      << ",\"j6_deg\":" << Number(j6_deg)
      << ",\"carrying\":" << Boolean(active.carrying)
      << ",\"step_index\":" << active.step_index
      << ",\"segment\":" << Quote(active.segment)
      << ",\"selected_equivalent_deg\":"
      << Number(active.selected_equivalent_deg)
      << ",\"transfer_mode\":" << Quote(active.transfer_mode)
      << ",\"last_error_code\":" << Quote(last_error)
      << ",\"message\":" << Quote(active.message)
      << ",\"planning\":" << ExecutionJson(snapshot.planning)
      << ",\"execution\":" << ExecutionJson(snapshot.execution) << "}";
  return out.str();
}

}  // namespace letbe
