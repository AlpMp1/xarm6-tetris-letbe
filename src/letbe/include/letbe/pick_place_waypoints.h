#pragma once

#include <array>

#include <opencv2/core.hpp>

#include "letbe/robot_state_snapshot.h"
#include "letbe/runtime_config.h"

namespace letbe {

std::array<Pose6, 6> BuildPickPlaceWaypoints(
    const MoveServiceConfig& config, const cv::Point2d& pick_mm,
    const cv::Point2d& place_mm, double pick_yaw_rad,
    double place_yaw_rad);

}  // namespace letbe
