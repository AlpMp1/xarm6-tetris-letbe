#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "letbe/j6_safety_planner.h"
#include "letbe/yaw_candidates.h"

namespace {

using letbe::J6ControlConfig;
using letbe::J6DecisionCode;
using letbe::J6RunPlan;
using letbe::J6StepDecision;
using letbe::Joint6;
using letbe::KinematicYawCandidate;
using letbe::TransferMotionConfig;

constexpr double kPi = 3.14159265358979323846;

double Deg(double value) { return value * kPi / 180.0; }

J6ControlConfig SafetyConfig() {
  J6ControlConfig config;
  config.safety_enabled = true;
  config.auto_unwind_enabled = true;
  config.center_deg = 0.0;
  config.planning_limit_deg = 150.0;
  config.hard_limit_deg = 180.0;
  config.prediction_margin_deg = 20.0;
  config.unwind_target_deg = 0.0;
  config.feedback_timeout_sec = 1.0;
  return config;
}

TransferMotionConfig TransferConfig() {
  TransferMotionConfig config;
  config.max_joint_jump_deg = 120.0;
  return config;
}

KinematicYawCandidate Candidate(std::size_t semantic_index,
                                std::initializer_list<double> j6_degrees) {
  KinematicYawCandidate candidate;
  candidate.semantic_index = semantic_index;
  for (const double j6_deg : j6_degrees) {
    Joint6 joints{};
    joints[5] = Deg(j6_deg);
    candidate.sampled_joints.push_back(joints);
  }
  return candidate;
}

J6StepDecision Select(const Joint6& current,
                      const std::vector<KinematicYawCandidate>& candidates,
                      bool available = true, double age_sec = 0.0,
                      bool carrying = false,
                      J6ControlConfig config = SafetyConfig()) {
  return letbe::SelectJ6Step(config, TransferConfig(), current, available,
                            age_sec, carrying, candidates);
}

TEST(J6SafetyPlannerTest, UnwrapsAcrossPiNearTheCurrentContinuousAngle) {
  EXPECT_NEAR(letbe::UnwrapNear(Deg(179.0), Deg(-179.0)), Deg(181.0), 1e-9);
  EXPECT_NEAR(letbe::UnwrapNear(Deg(-179.0), Deg(179.0)), Deg(-181.0),
              1e-9);
  EXPECT_NEAR(letbe::UnwrapNear(Deg(10.0), Deg(10.0)), Deg(10.0), 1e-9);
}

TEST(J6SafetyPlannerTest, EnforcesPlanningAndHardBoundariesExactly) {
  J6ControlConfig no_unwind = SafetyConfig();
  no_unwind.auto_unwind_enabled = false;
  EXPECT_EQ(Select(Joint6{}, {Candidate(0, {149.9})}, true, 0.0, false,
                   no_unwind)
                .code,
            J6DecisionCode::kUseCandidate);
  EXPECT_EQ(Select(Joint6{}, {Candidate(0, {150.0})}, true, 0.0, false,
                   no_unwind)
                .code,
            J6DecisionCode::kNoSafeCandidate);
  EXPECT_EQ(Select(Joint6{}, {Candidate(0, {180.0})}, true, 0.0, false,
                   no_unwind)
                .code,
            J6DecisionCode::kHardLimit);

  Joint6 already_hard{};
  already_hard[5] = Deg(180.0);
  EXPECT_EQ(Select(already_hard, {Candidate(0, {0.0})}).code,
            J6DecisionCode::kHardLimit);
}

TEST(J6SafetyPlannerTest, ChoosesShortPathToPlusNinetyOverMinus270) {
  const std::vector<KinematicYawCandidate> candidates = {
      Candidate(0, {-90.0, -180.0, -270.0}), Candidate(1, {45.0, 90.0})};
  const J6StepDecision decision = Select(Joint6{}, candidates);
  ASSERT_EQ(decision.code, J6DecisionCode::kUseCandidate);
  EXPECT_EQ(decision.selected_index, 1u);
  EXPECT_NEAR(decision.predicted_max_j6_rad, Deg(90.0), 1e-9);
}

TEST(J6SafetyPlannerTest, RequestsUnwindOnlyBeforeSuction) {
  Joint6 current{};
  current[5] = Deg(140.0);
  const std::vector<KinematicYawCandidate> candidates = {
      Candidate(0, {-140.0})};

  EXPECT_EQ(Select(current, candidates).code,
            J6DecisionCode::kUnwindThenReplan);
  const J6DecisionCode carrying_code =
      Select(current, candidates, true, 0.0, true).code;
  EXPECT_NE(carrying_code, J6DecisionCode::kUseCandidate);
  EXPECT_NE(carrying_code, J6DecisionCode::kUnwindThenReplan);

  J6ControlConfig disabled = SafetyConfig();
  disabled.auto_unwind_enabled = false;
  const J6DecisionCode disabled_code =
      Select(current, candidates, true, 0.0, false, disabled).code;
  EXPECT_NE(disabled_code, J6DecisionCode::kUseCandidate);
  EXPECT_NE(disabled_code, J6DecisionCode::kUnwindThenReplan);
}

TEST(J6SafetyPlannerTest, FrozenPathValidationNeverRequestsUnwind) {
  J6ControlConfig config = SafetyConfig();
  config.hard_limit_deg = 360.0;
  config.prediction_margin_deg = 0.0;
  Joint6 current{};
  current[5] = Deg(140.0);

  const J6StepDecision decision = letbe::ValidateFrozenJ6Path(
      config, TransferConfig(), current, true, 0.0,
      Candidate(0, {-140.0}));

  EXPECT_EQ(decision.code, J6DecisionCode::kNoSafeCandidate);
  EXPECT_NE(decision.code, J6DecisionCode::kUnwindThenReplan);
}

TEST(J6SafetyPlannerTest, FrozenPathValidationAcceptsOnlyTheProvidedPath) {
  const J6StepDecision decision = letbe::ValidateFrozenJ6Path(
      SafetyConfig(), TransferConfig(), Joint6{}, true, 0.0,
      Candidate(7, {10.0, 20.0}));

  ASSERT_EQ(decision.code, J6DecisionCode::kUseCandidate);
  EXPECT_EQ(decision.selected_index, 7u);
}

TEST(J6SafetyPlannerTest, RejectsMissingOrStaleFeedbackWhenSafetyIsOn) {
  const auto candidate = Candidate(0, {10.0});
  EXPECT_EQ(Select(Joint6{}, {candidate}, false).code,
            J6DecisionCode::kUnsafeFeedback);
  EXPECT_EQ(Select(Joint6{}, {candidate}, true, 1.01).code,
            J6DecisionCode::kUnsafeFeedback);
}

TEST(J6SafetyPlannerTest, SafetySwitchAllowsOfflinePlanningWithoutFeedback) {
  J6ControlConfig disabled = SafetyConfig();
  disabled.safety_enabled = false;
  EXPECT_EQ(Select(Joint6{}, {Candidate(0, {10.0})}, false, 100.0, false,
                   disabled)
                .code,
            J6DecisionCode::kUseCandidate);
}

TEST(J6SafetyPlannerTest, ContinuitySwitchKeepsTheBaselineCandidate) {
  J6ControlConfig disabled = SafetyConfig();
  disabled.continuity_enabled = false;
  const J6StepDecision decision = Select(
      Joint6{}, {Candidate(0, {100.0}), Candidate(1, {10.0})}, true, 0.0,
      false, disabled);
  ASSERT_EQ(decision.code, J6DecisionCode::kUseCandidate);
  EXPECT_EQ(decision.selected_index, 0u);
}

TEST(J6SafetyPlannerTest, ContinuityMasterSwitchSuppressesAutomaticUnwind) {
  J6ControlConfig disabled = SafetyConfig();
  disabled.continuity_enabled = false;
  disabled.auto_unwind_enabled = true;
  Joint6 current{};
  current[5] = Deg(140.0);

  const J6StepDecision decision = Select(
      current, {Candidate(0, {-140.0}), Candidate(1, {0.0})}, true, 0.0,
      false, disabled);

  EXPECT_NE(decision.code, J6DecisionCode::kUnwindThenReplan);
  EXPECT_NE(decision.code, J6DecisionCode::kUseCandidate);
}

TEST(J6SafetyPlannerTest, ContinuityMasterSwitchKeepsHardLimitProtection) {
  J6ControlConfig disabled = SafetyConfig();
  disabled.continuity_enabled = false;
  Joint6 current{};
  current[5] = Deg(disabled.hard_limit_deg);

  EXPECT_EQ(Select(current, {Candidate(0, {0.0})}, true, 0.0, false,
                   disabled)
                .code,
            J6DecisionCode::kHardLimit);
}

TEST(J6SafetyPlannerTest, DisabledContinuityUsesOnlyTheHardBoundary) {
  J6ControlConfig disabled = SafetyConfig();
  disabled.continuity_enabled = false;
  disabled.auto_unwind_enabled = true;

  EXPECT_NEAR(letbe::EffectiveJ6PlanningLimitRad(disabled), Deg(180.0),
              1e-9);
  EXPECT_EQ(Select(Joint6{}, {Candidate(0, {160.0})}, true, 0.0, false,
                   disabled)
                .code,
            J6DecisionCode::kUseCandidate);
  EXPECT_EQ(Select(Joint6{}, {Candidate(0, {180.0})}, true, 0.0, false,
                   disabled)
                .code,
            J6DecisionCode::kHardLimit);
}

TEST(J6SafetyPlannerTest, EnabledContinuityKeepsTheConfiguredSoftBoundary) {
  const J6ControlConfig enabled = SafetyConfig();

  EXPECT_NEAR(letbe::EffectiveJ6PlanningLimitRad(enabled), Deg(150.0),
              1e-9);
  EXPECT_EQ(Select(Joint6{}, {Candidate(0, {150.0})}, true, 0.0, false,
                   enabled)
                .code,
            J6DecisionCode::kNoSafeCandidate);
}

TEST(J6SafetyPlannerTest, EnforcesPredictionMarginIndependently) {
  J6ControlConfig config = SafetyConfig();
  config.planning_limit_deg = 170.0;
  config.auto_unwind_enabled = false;
  EXPECT_EQ(Select(Joint6{}, {Candidate(0, {160.0})}, true, 0.0, false,
                   config)
                .code,
            J6DecisionCode::kUseCandidate);
  EXPECT_EQ(Select(Joint6{}, {Candidate(0, {160.1})}, true, 0.0, false,
                   config)
                .code,
            J6DecisionCode::kNoSafeCandidate);
}

TEST(J6SafetyPlannerTest, SelectsMirroredZSCandidateButNeverInventsLOrT) {
  letbe::AppConfig config;
  config.strategy.reference_point_mode = letbe::ReferencePointMode::kStable;
  letbe::PlacementStep placement;
  placement.board_x = 2.0;
  placement.board_y = 3.0;
  placement.center_board_x = 4.0;
  placement.center_board_y = 5.0;
  const auto semantic = letbe::GenerateYawPlacementCandidates(
      config, placement, letbe::PieceColor::GREEN, 0.0, 0.0);
  ASSERT_EQ(semantic.size(), 2u);

  const J6StepDecision decision =
      Select(Joint6{}, {Candidate(0, {160.0}), Candidate(1, {30.0})});
  ASSERT_EQ(decision.code, J6DecisionCode::kUseCandidate);
  ASSERT_EQ(decision.selected_index, 1u);
  EXPECT_NEAR(semantic[decision.selected_index].place_board.x, 6.0, 1e-9);
  EXPECT_NEAR(semantic[decision.selected_index].place_board.y, 7.0, 1e-9);

  for (const auto color : {letbe::PieceColor::YELLOW,
                           letbe::PieceColor::PURPLE,
                           letbe::PieceColor::BROWN}) {
    EXPECT_EQ(letbe::GenerateYawPlacementCandidates(config, placement, color,
                                                     0.0, 0.0)
                  .size(),
              1u);
  }
}

TEST(J6SafetyPlannerTest, RejectsLargeJumpInAnotherJoint) {
  KinematicYawCandidate candidate = Candidate(0, {10.0});
  candidate.sampled_joints.front()[2] = Deg(121.0);
  J6ControlConfig config = SafetyConfig();
  config.auto_unwind_enabled = false;
  EXPECT_EQ(Select(Joint6{}, {candidate}, true, 0.0, false, config).code,
            J6DecisionCode::kNoSafeCandidate);
}

TEST(J6SafetyPlannerTest, PlansContinuousJ6ForHighLevelJointTransfer) {
  Joint6 current{};
  current[5] = Deg(170.0);
  Joint6 lift = current;
  lift[5] = Deg(-179.0);
  Joint6 place = lift;
  place[0] = Deg(20.0);
  place[5] = Deg(-170.0);

  J6ControlConfig config = SafetyConfig();
  config.planning_limit_deg = 210.0;
  config.hard_limit_deg = 220.0;
  config.prediction_margin_deg = 0.0;
  const letbe::JointTransferPlan plan = letbe::PlanJointTransfer(
      config, TransferConfig(), current, lift, place);

  ASSERT_TRUE(plan.ok) << plan.reason;
  ASSERT_EQ(plan.check_path.size(), 2u);
  EXPECT_NEAR(plan.lift_joints[5], Deg(181.0), 1e-9);
  EXPECT_NEAR(plan.transfer_joints[5], Deg(190.0), 1e-9);
}

TEST(J6SafetyPlannerTest, DisabledContinuityStillPlansHighJointTransfer) {
  J6ControlConfig disabled = SafetyConfig();
  disabled.continuity_enabled = false;
  Joint6 current{};
  Joint6 lift{};
  Joint6 place{};
  place[0] = Deg(20.0);
  place[5] = Deg(160.0);

  const letbe::JointTransferPlan plan = letbe::PlanJointTransfer(
      disabled, TransferConfig(), current, lift, place);

  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_NEAR(plan.transfer_joints[5], Deg(160.0), 1e-9);
}

TEST(J6SafetyPlannerTest, RejectsUnsafeJointTransferWithoutRequestingUnwind) {
  Joint6 current{};
  current[5] = Deg(140.0);
  Joint6 lift = current;
  Joint6 place = lift;
  place[5] = Deg(-140.0);

  const letbe::JointTransferPlan plan = letbe::PlanJointTransfer(
      SafetyConfig(), TransferConfig(), current, lift, place);

  EXPECT_FALSE(plan.ok);
  EXPECT_TRUE(plan.check_path.empty());
  EXPECT_FALSE(plan.reason.empty());
}

TEST(J6SafetyPlannerTest, UsesSemanticIndexAsDeterministicFinalTieBreak) {
  const J6StepDecision decision =
      Select(Joint6{}, {Candidate(9, {20.0}), Candidate(3, {20.0})});
  ASSERT_EQ(decision.code, J6DecisionCode::kUseCandidate);
  EXPECT_EQ(decision.selected_index, 3u);
}

TEST(J6SafetyPlannerTest, KeepsRepeated34StepRunsBounded) {
  std::vector<std::vector<KinematicYawCandidate>> steps;
  const std::vector<double> cycle = {-120.0, -60.0, 0.0, 60.0, 120.0};
  for (int step = 0; step < 34; ++step) {
    steps.push_back({Candidate(0, {cycle[step % cycle.size()]})});
  }

  Joint6 initial{};
  bool saw_unwind = false;
  for (int repetition = 0; repetition < 10; ++repetition) {
    const J6RunPlan plan = letbe::PlanJ6Run(
        SafetyConfig(), TransferConfig(), initial, true, 0.0, steps);
    ASSERT_TRUE(plan.ok) << "repeat=" << repetition << ": " << plan.reason;
    ASSERT_EQ(plan.steps.size(), 34u);
    for (const auto& step : plan.steps) {
      EXPECT_LT(std::abs(step.predicted_final_j6_rad), Deg(150.0));
      saw_unwind = saw_unwind || step.unwind_before;
    }
    initial = plan.predicted_final_joints;
    EXPECT_LT(std::abs(initial[5]), Deg(150.0));
  }
  EXPECT_TRUE(saw_unwind);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
