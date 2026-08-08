#include <gtest/gtest.h>

#include "letbe/pick_place_waypoints.h"

namespace {

using letbe::HeightModelType;
using letbe::MoveServiceConfig;
using letbe::Pose6;

TEST(PickPlaceWaypointsTest, BuildsTheSixExecutionLandmarksExactly) {
  MoveServiceConfig config;
  config.up_height_mm = 130.0;
  config.approach_height_delta_mm = 20.0;
  config.pick_roll_rad = 3.1;
  config.pick_pitch_rad = 0.1;
  config.place_roll_rad = 3.0;
  config.place_pitch_rad = -0.1;
  config.place_release_above_enabled = false;
  config.pick_z_model.type = HeightModelType::kPlane;
  config.pick_z_model.coefficients = {1.0, 2.0, 3.0, 0.0, 0.0, 0.0};
  config.place_z_model.type = HeightModelType::kPlane;
  config.place_z_model.coefficients = {-1.0, 1.0, 10.0, 0.0, 0.0, 0.0};

  const auto poses = letbe::BuildPickPlaceWaypoints(
      config, cv::Point2d(10.0, 20.0), cv::Point2d(30.0, 40.0), 0.2,
      -0.3);

  EXPECT_EQ(poses[0], (Pose6{10.0, 20.0, 150.0, 3.1, 0.1, 0.2}));
  EXPECT_EQ(poses[1], (Pose6{10.0, 20.0, 53.0, 3.1, 0.1, 0.2}));
  EXPECT_EQ(poses[2], (Pose6{10.0, 20.0, 130.0, 3.1, 0.1, 0.2}));
  EXPECT_EQ(poses[3], (Pose6{30.0, 40.0, 150.0, 3.0, -0.1, -0.3}));
  EXPECT_EQ(poses[4], (Pose6{30.0, 40.0, 20.0, 3.0, -0.1, -0.3}));
  EXPECT_EQ(poses[5], (Pose6{30.0, 40.0, 130.0, 3.0, -0.1, -0.3}));
}

TEST(PickPlaceWaypointsTest, AppliesConfiguredReleaseHeightOnlyAtRelease) {
  MoveServiceConfig config;
  config.up_height_mm = 100.0;
  config.approach_height_delta_mm = 10.0;
  config.place_release_above_enabled = true;
  config.place_release_above_delta_mm = 7.5;
  config.pick_z_model.type = HeightModelType::kPlane;
  config.pick_z_model.coefficients = {0.0, 0.0, 50.0, 0.0, 0.0, 0.0};
  config.place_z_model.type = HeightModelType::kPlane;
  config.place_z_model.coefficients = {0.0, 0.0, 60.0, 0.0, 0.0, 0.0};

  const auto poses = letbe::BuildPickPlaceWaypoints(
      config, cv::Point2d(1.0, 2.0), cv::Point2d(3.0, 4.0), 0.0, 0.0);

  EXPECT_DOUBLE_EQ(poses[1][2], 50.0);
  EXPECT_DOUBLE_EQ(poses[3][2], 110.0);
  EXPECT_DOUBLE_EQ(poses[4][2], 67.5);
  EXPECT_DOUBLE_EQ(poses[5][2], 100.0);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
