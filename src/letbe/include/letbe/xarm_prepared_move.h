#pragma once

#include <functional>
#include <string>

namespace letbe {
namespace calibration {

using XArmMotionStep = std::function<bool(std::string*)>;

inline bool ExecutePreparedXArmMove(
    const XArmMotionStep& clear_err,
    const XArmMotionStep& motion_ctrl,
    const XArmMotionStep& set_mode,
    const XArmMotionStep& set_state,
    const XArmMotionStep& move_line,
    std::string* error) {
  if (error != nullptr) {
    error->clear();
  }

  const auto run_step = [error](const char* name,
                                const XArmMotionStep& step) {
    std::string detail;
    if (step(&detail)) {
      return true;
    }
    if (error != nullptr) {
      *error = name;
      if (!detail.empty()) {
        *error += ": " + detail;
      }
    }
    return false;
  };

  return run_step("clear_err", clear_err) &&
         run_step("motion_ctrl", motion_ctrl) &&
         run_step("set_mode", set_mode) &&
         run_step("set_state", set_state) &&
         run_step("move_line", move_line);
}

}  // namespace calibration
}  // namespace letbe
