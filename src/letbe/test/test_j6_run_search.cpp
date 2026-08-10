#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "letbe/j6_run_search.h"

namespace {

using letbe::FrozenJ6RunPlan;
using letbe::J6RunExpansion;
using letbe::J6RunSearchState;
using letbe::J6RunTransition;
using letbe::Joint6;
using letbe::Pose6;
using letbe::RobotCommand;

constexpr double kPi = 3.14159265358979323846;

J6RunTransition Transition(std::size_t semantic_index, double terminal_j6,
                           double maximum_absolute_j6, double j6_travel,
                           double joint_travel, bool fallback = false,
                           bool unwind = false) {
  J6RunTransition transition;
  transition.command.transfer_mode = "joint";
  transition.final_pose[0] = static_cast<double>(semantic_index);
  transition.final_joints[0] = static_cast<double>(semantic_index + 1);
  transition.final_joints[5] = terminal_j6;
  transition.checked_path = {transition.final_joints};
  transition.semantic_index = semantic_index;
  transition.cartesian_fallback = fallback;
  transition.unwind_before = unwind;
  transition.maximum_absolute_j6_rad = maximum_absolute_j6;
  transition.j6_travel_rad = j6_travel;
  transition.joint_travel_rad = joint_travel;
  return transition;
}

std::vector<std::size_t> SemanticIndices(const FrozenJ6RunPlan& plan) {
  std::vector<std::size_t> result;
  for (const J6RunTransition& transition : plan.steps) {
    result.push_back(transition.semantic_index);
  }
  return result;
}

TEST(J6RunSearchTest, FindsCompleteRunEvenWhenCheapestFirstStepDeadEnds) {
  std::vector<std::size_t> expanded_step_one_states;
  const auto expand = [&](std::size_t step,
                          const J6RunSearchState& state) -> J6RunExpansion {
    J6RunExpansion expansion;
    if (step == 0) {
      expansion.transitions = {Transition(0, 0.1, 0.1, 0.1, 0.1),
                               Transition(1, 0.2, 0.2, 0.2, 0.2)};
    } else {
      expanded_step_one_states.push_back(
          static_cast<std::size_t>(state.joints[0] - 1.0));
      if (state.joints[0] == 2.0) {
        expansion.transitions = {Transition(0, 0.3, 0.3, 0.1, 0.1)};
      }
    }
    return expansion;
  };

  const FrozenJ6RunPlan plan =
      letbe::SearchJ6Run(Pose6{}, Joint6{}, 2, 8, expand);

  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_EQ(SemanticIndices(plan), (std::vector<std::size_t>{1, 0}));
  EXPECT_EQ(plan.expanded_states, 3u);
  EXPECT_EQ(expanded_step_one_states, (std::vector<std::size_t>{0, 1}));
}

TEST(J6RunSearchTest, RejectsZeroBeamWithoutCallingExpander) {
  std::size_t calls = 0;
  const auto expand = [&](std::size_t,
                          const J6RunSearchState&) -> J6RunExpansion {
    ++calls;
    return {};
  };
  const FrozenJ6RunPlan plan =
      letbe::SearchJ6Run(Pose6{}, Joint6{}, 1, 0, expand);
  EXPECT_FALSE(plan.ok);
  EXPECT_EQ(calls, 0u);
}

TEST(J6RunSearchTest, ReportsRootFailureWithoutAPartialPlan) {
  const auto expand = [](std::size_t,
                         const J6RunSearchState&) -> J6RunExpansion {
    J6RunExpansion expansion;
    expansion.rejection_reasons = {"no IK solution"};
    return expansion;
  };
  const FrozenJ6RunPlan plan =
      letbe::SearchJ6Run(Pose6{}, Joint6{}, 2, 1, expand);
  EXPECT_FALSE(plan.ok);
  EXPECT_EQ(plan.deepest_step, 0u);
  EXPECT_TRUE(plan.steps.empty());
  EXPECT_NE(plan.reason.find("no IK solution"), std::string::npos);
}

TEST(J6RunSearchTest, RepeatsIdenticalGraphsWithIdenticalSemanticChoices) {
  const auto expand = [](std::size_t step,
                         const J6RunSearchState&) -> J6RunExpansion {
    J6RunExpansion expansion;
    expansion.transitions = {Transition(7, 0.4 + step, 0.4, 0.2, 0.3),
                             Transition(3, 0.2 + step, 0.2, 0.2, 0.3)};
    return expansion;
  };
  const FrozenJ6RunPlan first =
      letbe::SearchJ6Run(Pose6{}, Joint6{}, 4, 2, expand);
  const FrozenJ6RunPlan second =
      letbe::SearchJ6Run(Pose6{}, Joint6{}, 4, 2, expand);
  ASSERT_TRUE(first.ok) << first.reason;
  ASSERT_TRUE(second.ok) << second.reason;
  EXPECT_EQ(SemanticIndices(first), SemanticIndices(second));
}

TEST(J6RunSearchTest, RanksFallbacksBeforeAllOtherCostTerms) {
  const auto expand = [](std::size_t,
                         const J6RunSearchState&) -> J6RunExpansion {
    J6RunExpansion expansion;
    expansion.transitions = {Transition(0, 0.1, 0.1, 0.1, 0.1, true),
                             Transition(1, 0.9, 0.9, 0.9, 0.9)};
    return expansion;
  };
  const auto plan = letbe::SearchJ6Run(Pose6{}, Joint6{}, 1, 2, expand);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_EQ(SemanticIndices(plan), (std::vector<std::size_t>{1}));
}

TEST(J6RunSearchTest, RanksUnwindsAfterFallbacks) {
  const auto expand = [](std::size_t,
                         const J6RunSearchState&) -> J6RunExpansion {
    J6RunExpansion expansion;
    expansion.transitions = {Transition(0, 0.1, 0.1, 0.1, 0.1, false, true),
                             Transition(1, 0.9, 0.9, 0.9, 0.9)};
    return expansion;
  };
  const auto plan = letbe::SearchJ6Run(Pose6{}, Joint6{}, 1, 2, expand);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_EQ(SemanticIndices(plan), (std::vector<std::size_t>{1}));
}

TEST(J6RunSearchTest, RanksBoundaryExposureBeforeTravel) {
  const auto expand = [](std::size_t,
                         const J6RunSearchState&) -> J6RunExpansion {
    J6RunExpansion expansion;
    expansion.transitions = {Transition(0, 0.2, 0.8, 0.1, 0.1),
                             Transition(1, 0.5, 0.3, 4.0, 4.0)};
    return expansion;
  };
  const auto plan = letbe::SearchJ6Run(Pose6{}, Joint6{}, 1, 2, expand);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_EQ(SemanticIndices(plan), (std::vector<std::size_t>{1}));
}

TEST(J6RunSearchTest, RanksJ6TravelBeforeTotalJointTravel) {
  const auto expand = [](std::size_t,
                         const J6RunSearchState&) -> J6RunExpansion {
    J6RunExpansion expansion;
    expansion.transitions = {Transition(0, 0.2, 0.3, 2.0, 2.0),
                             Transition(1, 0.5, 0.3, 0.1, 8.0)};
    return expansion;
  };
  const auto plan = letbe::SearchJ6Run(Pose6{}, Joint6{}, 1, 2, expand);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_EQ(SemanticIndices(plan), (std::vector<std::size_t>{1}));
}

TEST(J6RunSearchTest, RejectsNonFiniteTransitionsAndEmptyPaths) {
  const auto expand = [](std::size_t,
                         const J6RunSearchState&) -> J6RunExpansion {
    J6RunExpansion expansion;
    J6RunTransition non_finite = Transition(0, 0.1, 0.1, 0.1, 0.1);
    non_finite.j6_travel_rad = std::numeric_limits<double>::infinity();
    J6RunTransition empty_path = Transition(1, 0.2, 0.2, 0.2, 0.2);
    empty_path.checked_path.clear();
    J6RunTransition safe = Transition(2, 0.3, 0.3, 0.3, 0.3);
    expansion.transitions = {non_finite, empty_path, safe};
    return expansion;
  };
  const auto plan = letbe::SearchJ6Run(Pose6{}, Joint6{}, 1, 3, expand);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_EQ(SemanticIndices(plan), (std::vector<std::size_t>{2}));
}

TEST(J6RunSearchTest, KeepsTwoWideSearchBoundedAcrossThirtyFourLayers) {
  const auto expand = [](std::size_t step,
                         const J6RunSearchState&) -> J6RunExpansion {
    J6RunExpansion expansion;
    expansion.transitions = {Transition(0, 0.1 + step, 0.2, 0.1, 0.1),
                             Transition(1, 0.2 + step, 0.3, 0.1, 0.1),
                             Transition(2, 0.3 + step, 0.4, 0.1, 0.1)};
    return expansion;
  };
  const auto plan = letbe::SearchJ6Run(Pose6{}, Joint6{}, 34, 2, expand);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_LE(plan.expanded_states, 67u);
}

TEST(J6RunSearchTest, ReportsProgressForEverySuccessfulLayer) {
  std::vector<std::size_t> completed;
  const auto expand = [](std::size_t step,
                         const J6RunSearchState&) -> J6RunExpansion {
    J6RunExpansion expansion;
    expansion.transitions = {Transition(0, 0.01 * step, 0.1, 0.1, 0.1)};
    return expansion;
  };
  const auto progress = [&](std::size_t completed_steps, std::size_t,
                            std::size_t) { completed.push_back(completed_steps); };
  const auto plan =
      letbe::SearchJ6Run(Pose6{}, Joint6{}, 34, 2, expand, progress);
  ASSERT_TRUE(plan.ok) << plan.reason;
  ASSERT_EQ(completed.size(), 34u);
  for (std::size_t i = 0; i < completed.size(); ++i) {
    EXPECT_EQ(completed[i], i + 1);
  }
}

TEST(J6RunSearchTest, CapturedLateDeadEndCanReviseEarlierChoice) {
  constexpr std::size_t kCommands = 34;
  const auto expand = [](std::size_t step,
                         const J6RunSearchState& state) -> J6RunExpansion {
    J6RunExpansion expansion;
    if (step == 0) {
      J6RunTransition greedy = Transition(0, 0.1, 0.1, 0.1, 0.1);
      greedy.final_joints[0] = 1.0;
      J6RunTransition globally_safe = Transition(1, 0.2, 0.2, 0.2, 0.2);
      globally_safe.final_joints[0] = 2.0;
      globally_safe.final_pose[5] = 0.2;
      expansion.transitions = {greedy, globally_safe};
      return expansion;
    }

    const bool safe_branch = state.joints[0] == 2.0;
    if (step == 24 && !safe_branch) {
      expansion.rejection_reasons = {
          "captured step 25 has no candidate inside configured limits"};
      return expansion;
    }
    J6RunTransition next = Transition(
        0, 0.01 * static_cast<double>(step), 0.4, 0.1, 0.2,
        step == 10, step == 15);
    next.final_joints[0] = state.joints[0];
    next.checked_path.front()[0] = state.joints[0];
    next.final_pose = state.pose;
    if (next.unwind_before) {
      next.final_pose[5] = state.pose[5] + 0.5;
    }
    expansion.transitions = {next};
    return expansion;
  };

  const FrozenJ6RunPlan plan =
      letbe::SearchJ6Run(Pose6{}, Joint6{}, kCommands, 8, expand);

  ASSERT_TRUE(plan.ok) << plan.reason;
  ASSERT_EQ(plan.steps.size(), kCommands);
  EXPECT_EQ(plan.steps.front().semantic_index, 1u);
  EXPECT_EQ(plan.final_state.unwind_count, 1u);
  EXPECT_EQ(plan.final_state.cartesian_fallback_count, 1u);
  EXPECT_NE(plan.steps[15].final_pose[5], plan.steps[14].final_pose[5]);
  for (const J6RunTransition& step : plan.steps) {
    for (const Joint6& sample : step.checked_path) {
      EXPECT_LT(std::abs(sample[5]), 150.0 * kPi / 180.0);
      EXPECT_LT(std::abs(sample[5]), 180.0 * kPi / 180.0);
    }
  }
}

TEST(J6RunSearchTest, SeededCandidateGraphsKeepSuccessfulPlansFiniteAndBounded) {
  constexpr double kPlanningLimit = 2.0;
  constexpr double kHardLimit = 2.5;
  std::mt19937 generator(0x5eeda11u);
  std::uniform_real_distribution<double> j6_distribution(-1.9, 1.9);
  std::uniform_int_distribution<int> count_distribution(1, 3);

  for (int graph = 0; graph < 100; ++graph) {
    std::vector<std::vector<J6RunTransition>> layers(6);
    for (std::size_t step = 0; step < layers.size(); ++step) {
      const int candidate_count = count_distribution(generator);
      for (int candidate = 0; candidate < candidate_count; ++candidate) {
        const double j6 = j6_distribution(generator);
        layers[step].push_back(Transition(
            static_cast<std::size_t>(candidate), j6, std::abs(j6),
            std::abs(j6), std::abs(j6) + 0.1));
      }
    }
    const auto expand = [&layers](std::size_t step,
                                  const J6RunSearchState&) -> J6RunExpansion {
      J6RunExpansion expansion;
      expansion.transitions = layers[step];
      return expansion;
    };
    const FrozenJ6RunPlan plan =
        letbe::SearchJ6Run(Pose6{}, Joint6{}, layers.size(), 3, expand);
    if (!plan.ok) {
      continue;
    }
    ASSERT_EQ(plan.steps.size(), layers.size()) << "graph=" << graph;
    for (const J6RunTransition& transition : plan.steps) {
      for (const Joint6& sample : transition.checked_path) {
        for (double value : sample) {
          EXPECT_TRUE(std::isfinite(value)) << "graph=" << graph;
        }
        EXPECT_LT(std::abs(sample[5]), kPlanningLimit) << "graph=" << graph;
        EXPECT_LT(std::abs(sample[5]), kHardLimit) << "graph=" << graph;
      }
    }
  }
}

TEST(J6RunSearchTest, FrozenStartRecheckUsesToleranceAndWrappedJ6) {
  Joint6 planned{};
  Joint6 live{};
  const double tolerance = 3.0 * kPi / 180.0;

  live[2] = 2.0 * kPi / 180.0;
  EXPECT_FALSE(letbe::FrozenStartRequiresRecheck(planned, live, tolerance));

  live[2] = 4.0 * kPi / 180.0;
  EXPECT_TRUE(letbe::FrozenStartRequiresRecheck(planned, live, tolerance));

  planned = Joint6{};
  live = Joint6{};
  planned[5] = 179.0 * kPi / 180.0;
  live[5] = -179.0 * kPi / 180.0;
  EXPECT_FALSE(letbe::FrozenStartRequiresRecheck(planned, live, tolerance));
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
