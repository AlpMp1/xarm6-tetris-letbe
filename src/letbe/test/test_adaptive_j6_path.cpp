#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "letbe/adaptive_j6_path.h"
#include "letbe/xarm_planning_client.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

letbe::AdaptiveJ6Options Options() {
  letbe::AdaptiveJ6Options options;
  options.coarse_translation_mm = 200.0;
  options.coarse_rotation_rad = 30.0 * kPi / 180.0;
  options.minimum_translation_mm = 20.0;
  options.minimum_rotation_rad = 5.0 * kPi / 180.0;
  options.max_joint_jump_rad = 0.5;
  options.midpoint_j6_tolerance_rad = 0.03;
  options.j6_center_rad = 0.0;
  options.planning_limit_rad = 150.0 * kPi / 180.0;
  options.hard_limit_rad = kPi;
  return options;
}

letbe::Pose6 PoseAt(double x) {
  return letbe::Pose6{x, 0, 0, 0, 0, 0};
}

TEST(AdaptiveJ6PathTest, SmoothPathUsesFewerCallsThanFixedSampling) {
  const auto resolver = [](const letbe::Pose6& pose, const letbe::Joint6&) {
    letbe::AdaptiveResolvedPoint point;
    point.ok = true;
    point.joints[5] = pose[0] / 1000.0;
    return point;
  };

  const auto result = letbe::ResolveAdaptiveJ6Path(
      PoseAt(0), {PoseAt(100)}, letbe::Joint6{}, Options(), resolver);
  const auto fixed = letbe::SampleCartesianPath(
      PoseAt(0), {PoseAt(100)}, 20.0, 5.0 * kPi / 180.0);

  ASSERT_TRUE(result.ok) << result.reason;
  EXPECT_LT(result.resolver_calls, fixed.size());
  EXPECT_EQ(2u, result.poses.size());
  EXPECT_EQ(result.poses.size(), result.joints.size());
}

TEST(AdaptiveJ6PathTest, NonlinearMidpointForcesSubdivision) {
  const auto resolver = [](const letbe::Pose6& pose, const letbe::Joint6&) {
    letbe::AdaptiveResolvedPoint point;
    point.ok = true;
    point.joints[5] = pose[0] * pose[0] / 50000.0;
    return point;
  };

  const auto result = letbe::ResolveAdaptiveJ6Path(
      PoseAt(0), {PoseAt(100)}, letbe::Joint6{}, Options(), resolver);

  ASSERT_TRUE(result.ok) << result.reason;
  EXPECT_GT(result.resolver_calls, 2u);
  EXPECT_GT(result.poses.size(), 2u);
}

TEST(AdaptiveJ6PathTest, BranchJumpRefinesThenFailsAtMinimumGranularity) {
  const auto resolver = [](const letbe::Pose6& pose, const letbe::Joint6&) {
    letbe::AdaptiveResolvedPoint point;
    point.ok = true;
    point.joints[3] = pose[0] >= 50.0 ? 2.0 : 0.0;
    return point;
  };

  const auto result = letbe::ResolveAdaptiveJ6Path(
      PoseAt(0), {PoseAt(100)}, letbe::Joint6{}, Options(), resolver);

  EXPECT_FALSE(result.ok);
  EXPECT_NE(std::string::npos, result.reason.find("joint branch"));
  EXPECT_GT(result.resolver_calls, 2u);
}

TEST(AdaptiveJ6PathTest, RejectsJ6PlanningBoundaryCrossing) {
  const auto resolver = [](const letbe::Pose6& pose, const letbe::Joint6&) {
    letbe::AdaptiveResolvedPoint point;
    point.ok = true;
    point.joints[5] = pose[0] * 2.7 / 100.0;
    return point;
  };

  auto options = Options();
  options.max_joint_jump_rad = 3.0;
  const auto result = letbe::ResolveAdaptiveJ6Path(
      PoseAt(0), {PoseAt(100)}, letbe::Joint6{}, options, resolver);

  EXPECT_FALSE(result.ok);
  EXPECT_NE(std::string::npos, result.reason.find("planning J6 limit"));
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
