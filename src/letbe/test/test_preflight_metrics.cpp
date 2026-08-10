#include <gtest/gtest.h>

#include "letbe/preflight_metrics.h"

namespace {

TEST(PreflightMetricsTest, FormatsEveryStageAndCounterOnOneStableLine) {
  letbe::PreflightMetrics metrics;
  metrics.logical_sec = 0.012;
  metrics.kinematic_sec = 1.234;
  metrics.controller_sec = 0.456;
  metrics.total_sec = 1.702;
  metrics.ik_calls = 40;
  metrics.fk_calls = 3;
  metrics.cartesian_check_calls = 34;
  metrics.joint_check_calls = 12;
  metrics.motion_check_calls = 1;
  metrics.sample_count = 42;
  metrics.finalist_count = 2;

  EXPECT_EQ(
      "J6 preflight timing: total=1.702s, logical=0.012s, "
      "kinematic=1.234s, controller=0.456s, finalists=2, samples=42, "
      "ik_calls=40, fk_calls=3, motion_checks=1, cartesian_checks=34, "
      "joint_checks=12",
      letbe::FormatPreflightMetrics(metrics));
}

TEST(PreflightMetricsTest, FormatsControllerPreflightProgress) {
  EXPECT_EQ("本地预检完成，控制器整轮校验中（204 段）",
            letbe::FormatControllerPreflightStatus(204));
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
