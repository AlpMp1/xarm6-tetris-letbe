#include "letbe/pick_place_waypoints.h"

namespace letbe {

std::array<Pose6, 6> BuildPickPlaceWaypoints(
    const MoveServiceConfig& config, const cv::Point2d& pick_mm,
    const cv::Point2d& place_mm, double pick_yaw_rad,
    double place_yaw_rad) {
  const double pick_z =
      EvaluateHeightModel(config.pick_z_model, pick_mm.x, pick_mm.y);
  const double place_z =
      EvaluateHeightModel(config.place_z_model, place_mm.x, place_mm.y);
  const double approach_z =
      config.up_height_mm + config.approach_height_delta_mm;
  const double release_z =
      config.place_release_above_enabled
          ? place_z + config.place_release_above_delta_mm
          : place_z;

  return {
      Pose6{pick_mm.x, pick_mm.y, approach_z, config.pick_roll_rad,
            config.pick_pitch_rad, pick_yaw_rad},
      Pose6{pick_mm.x, pick_mm.y, pick_z, config.pick_roll_rad,
            config.pick_pitch_rad, pick_yaw_rad},
      Pose6{pick_mm.x, pick_mm.y, config.up_height_mm, config.pick_roll_rad,
            config.pick_pitch_rad, pick_yaw_rad},
      Pose6{place_mm.x, place_mm.y, approach_z, config.place_roll_rad,
            config.place_pitch_rad, place_yaw_rad},
      Pose6{place_mm.x, place_mm.y, release_z, config.place_roll_rad,
            config.place_pitch_rad, place_yaw_rad},
      Pose6{place_mm.x, place_mm.y, config.up_height_mm,
            config.place_roll_rad, config.place_pitch_rad, place_yaw_rad},
  };
}

}  // namespace letbe
