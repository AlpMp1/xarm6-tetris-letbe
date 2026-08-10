#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <vector>

#include "letbe/yaw_run_search.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

letbe::RobotCommand CommandWithRelativeYaws(
    std::initializer_list<double> relative_yaws) {
  letbe::RobotCommand command;
  command.pick_yaw_rad = 0.0;
  for (const double yaw : relative_yaws) {
    letbe::YawPlacementCandidate candidate;
    candidate.relative_place_yaw_rad = yaw;
    candidate.equivalence_delta_rad = yaw;
    command.yaw_candidates.push_back(candidate);
  }
  return command;
}

std::vector<std::size_t> Indices(const letbe::YawRunPlan& plan) {
  std::vector<std::size_t> indices;
  for (const letbe::YawRunOption& step : plan.steps) {
    indices.push_back(step.semantic_index);
  }
  return indices;
}

TEST(YawRunSearchTest, IdenticalInputProducesIdenticalOrderedPlans) {
  const std::vector<letbe::RobotCommand> commands{
      CommandWithRelativeYaws({0.5, -0.5}),
      CommandWithRelativeYaws({0.25, -0.25})};

  const auto first = letbe::SearchYawRuns(commands, 0.0, true, 4, 8);
  const auto second = letbe::SearchYawRuns(commands, 0.0, true, 4, 8);

  ASSERT_EQ(first.size(), second.size());
  for (std::size_t index = 0; index < first.size(); ++index) {
    EXPECT_EQ(Indices(first[index]), Indices(second[index]));
    EXPECT_DOUBLE_EQ(first[index].maximum_proxy_abs_rad,
                     second[index].maximum_proxy_abs_rad);
    EXPECT_DOUBLE_EQ(first[index].total_rotation_rad,
                     second[index].total_rotation_rad);
  }
}

TEST(YawRunSearchTest, ContinuityChoosesLowerRotationEquivalent) {
  const std::vector<letbe::RobotCommand> commands{
      CommandWithRelativeYaws({kPi, 0.0})};

  const auto plans = letbe::SearchYawRuns(commands, 0.0, true, 2, 4);

  ASSERT_FALSE(plans.empty());
  ASSERT_EQ(1u, plans.front().steps.size());
  EXPECT_EQ(1u, plans.front().steps.front().semantic_index);
  EXPECT_NEAR(0.0, plans.front().total_rotation_rad, 1e-12);
}

TEST(YawRunSearchTest, DisabledContinuityKeepsLegacyFirstAndFallbackLater) {
  const std::vector<letbe::RobotCommand> commands{
      CommandWithRelativeYaws({1.0, 0.0}),
      CommandWithRelativeYaws({1.0, 0.0})};

  const auto plans = letbe::SearchYawRuns(commands, 0.0, false, 4, 8);

  ASSERT_GE(plans.size(), 2u);
  EXPECT_EQ((std::vector<std::size_t>{0, 0}), Indices(plans.front()));
  bool found_equivalent_fallback = false;
  for (std::size_t index = 1; index < plans.size(); ++index) {
    if (Indices(plans[index]) != std::vector<std::size_t>({0, 0})) {
      found_equivalent_fallback = true;
    }
  }
  EXPECT_TRUE(found_equivalent_fallback);
}

TEST(YawRunSearchTest, ThirtyFourStepBenchmarkStaysUnderOneHundredMilliseconds) {
  std::vector<letbe::RobotCommand> commands;
  for (int index = 0; index < 34; ++index) {
    commands.push_back(CommandWithRelativeYaws(
        {0.0, 0.5 * kPi, kPi, -0.5 * kPi}));
  }

  const auto started = std::chrono::steady_clock::now();
  const auto plans = letbe::SearchYawRuns(commands, 0.0, true, 8, 16);
  const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - started);

  ASSERT_FALSE(plans.empty());
  EXPECT_LE(plans.size(), 8u);
  EXPECT_EQ(34u, plans.front().steps.size());
  EXPECT_LT(elapsed.count(), 100);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
