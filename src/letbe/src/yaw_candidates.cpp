#include "letbe/yaw_candidates.h"

#include <cmath>

namespace letbe {
namespace {

constexpr double kPi = 3.14159265358979323846;

bool StableReferenceEnabledForColor(const StrategyConfig& config,
                                    PieceColor color) {
  if (config.reference_point_mode != ReferencePointMode::kStable) {
    return false;
  }
  switch (color) {
    case PieceColor::ORANGE:
      return config.stable_orange_enabled;
    case PieceColor::RED:
      return config.stable_red_enabled;
    case PieceColor::YELLOW:
      return config.stable_yellow_enabled;
    case PieceColor::PURPLE:
      return config.stable_purple_enabled;
    case PieceColor::GREEN:
      return config.stable_green_enabled;
    case PieceColor::BLUE:
      return config.stable_blue_enabled;
    case PieceColor::BROWN:
      return config.stable_brown_enabled;
    default:
      return false;
  }
}

double ResolveEquivalenceDeg(double color_specific_deg,
                             double fallback_deg) {
  return color_specific_deg >= 0.0 ? color_specific_deg : fallback_deg;
}

cv::Point2d AdjustPlaceReference(const PlacementStep& placement,
                                 double delta_rad, bool* adjusted) {
  const cv::Point2d reference(placement.board_x, placement.board_y);
  const cv::Point2d center(placement.center_board_x,
                           placement.center_board_y);
  const double delta = NormalizeYaw(delta_rad);
  if (std::abs(delta) < 1e-6) {
    *adjusted = false;
    return reference;
  }

  const cv::Point2d offset(reference.x - center.x, reference.y - center.y);
  const cv::Point2d rotated(std::cos(delta) * offset.x -
                                std::sin(delta) * offset.y,
                            std::sin(delta) * offset.x +
                                std::cos(delta) * offset.y);
  const cv::Point2d result(center.x + rotated.x, center.y + rotated.y);
  *adjusted = std::hypot(reference.x - result.x,
                         reference.y - result.y) > 1e-6;
  return result;
}

}  // namespace

double NormalizeYaw(double angle_rad) {
  while (angle_rad > kPi) {
    angle_rad -= 2.0 * kPi;
  }
  while (angle_rad <= -kPi) {
    angle_rad += 2.0 * kPi;
  }
  return angle_rad;
}

double ShortestYawDelta(double from_rad, double to_rad) {
  return NormalizeYaw(to_rad - from_rad);
}

double EquivalencePeriodDeg(PieceColor color, const AppConfig& config) {
  const YawEquivalenceConfig& yaw = config.yaw_equivalence;
  if (!yaw.place_yaw_equivalence_enabled) {
    return 0.0;
  }
  switch (color) {
    case PieceColor::ORANGE:
      return StableReferenceEnabledForColor(config.strategy, color)
                 ? yaw.square_equivalence_deg
                 : 0.0;
    case PieceColor::RED:
      return StableReferenceEnabledForColor(config.strategy, color)
                 ? yaw.line_equivalence_deg
                 : 0.0;
    case PieceColor::GREEN:
      return ResolveEquivalenceDeg(yaw.green_equivalence_deg,
                                   yaw.coded_equivalence_deg);
    case PieceColor::BLUE:
      return ResolveEquivalenceDeg(yaw.blue_equivalence_deg,
                                   yaw.coded_equivalence_deg);
    // L and T pieces are orientation-sensitive and have no valid rotational
    // equivalence even if an obsolete configuration value says otherwise.
    case PieceColor::YELLOW:
    case PieceColor::PURPLE:
    case PieceColor::BROWN:
    default:
      return 0.0;
  }
}

std::vector<YawPlacementCandidate> GenerateYawPlacementCandidates(
    const AppConfig& config, const PlacementStep& placement, PieceColor color,
    double raw_place_yaw_rad, double legacy_pick_yaw_rad) {
  std::vector<double> semantic_yaws;
  const auto add_yaw = [&](double yaw) {
    const double normalized = NormalizeYaw(yaw);
    for (const double existing : semantic_yaws) {
      if (std::abs(ShortestYawDelta(existing, normalized)) < 1e-6) {
        return;
      }
    }
    semantic_yaws.push_back(normalized);
  };

  const double period_deg = EquivalencePeriodDeg(color, config);
  const double period_rad = period_deg * kPi / 180.0;
  if (period_rad <= 1e-6 || period_rad > 2.0 * kPi) {
    add_yaw(raw_place_yaw_rad);
  } else {
    for (int multiple = -8; multiple <= 8; ++multiple) {
      add_yaw(raw_place_yaw_rad + multiple * period_rad);
    }
  }

  std::vector<YawPlacementCandidate> candidates;
  candidates.reserve(semantic_yaws.size());
  for (const double semantic_yaw : semantic_yaws) {
    YawPlacementCandidate candidate;
    candidate.relative_place_yaw_rad =
        ShortestYawDelta(legacy_pick_yaw_rad, semantic_yaw);
    candidate.equivalence_delta_rad =
        ShortestYawDelta(raw_place_yaw_rad, semantic_yaw);
    candidate.place_board = AdjustPlaceReference(
        placement, candidate.equivalence_delta_rad,
        &candidate.place_reference_adjusted);
    candidates.push_back(candidate);
  }
  return candidates;
}

}  // namespace letbe
