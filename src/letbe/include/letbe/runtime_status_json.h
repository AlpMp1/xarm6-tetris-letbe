#pragma once

#include <string>

#include "letbe/robot_connection.h"
#include "letbe/robot_state_snapshot.h"
#include "letbe/runtime_config.h"

namespace letbe {

struct ExecutionStatusView {
  int step_index = 0;
  std::string segment;
  bool carrying = false;
  double selected_equivalent_deg = 0.0;
  bool planned_unwind = false;
  std::string unwind_reason;
  std::string transfer_mode = "cartesian";
  std::string error_code = "none";
  std::string message;
};

struct RuntimeStatusSnapshot {
  RobotConnectionSnapshot connection;
  RobotStateSnapshot robot;
  J6ControlConfig j6_config;
  ExecutionStatusView planning;
  ExecutionStatusView execution;
};

// Returns one JSON object. This boundary is deliberately ROS-free so status
// units and angle units can be regression tested without launching a driver.
std::string BuildRuntimeStatusJson(const RuntimeStatusSnapshot& snapshot);

}  // namespace letbe
