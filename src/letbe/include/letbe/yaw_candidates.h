#pragma once

#include <vector>

#include "letbe/runtime_config.h"
#include "letbe/types.h"

namespace letbe {

double NormalizeYaw(double angle_rad);
double ShortestYawDelta(double from_rad, double to_rad);
double EquivalencePeriodDeg(PieceColor color, const AppConfig& config);

std::vector<YawPlacementCandidate> GenerateYawPlacementCandidates(
    const AppConfig& config, const PlacementStep& placement, PieceColor color,
    double raw_place_yaw_rad, double legacy_pick_yaw_rad);

}  // namespace letbe
