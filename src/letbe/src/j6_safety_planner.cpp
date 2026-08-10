#include "letbe/j6_safety_planner.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <tuple>

namespace letbe {
namespace {

constexpr double kPi = 3.14159265358979323846;

double DegToRad(double value) { return value * kPi / 180.0; }

bool AllFinite(const Joint6& joints) {
  return std::all_of(joints.begin(), joints.end(),
                     [](double value) { return std::isfinite(value); });
}

struct CandidateEvaluation {
  bool safe = false;
  bool hard_limit = false;
  std::size_t candidate_position = 0;
  std::size_t semantic_index = 0;
  double minimum_j6 = 0.0;
  double maximum_j6 = 0.0;
  double maximum_absolute_j6 = 0.0;
  double total_j6_travel = 0.0;
  double maximum_other_joint_delta = 0.0;
  double total_joint_travel = 0.0;
  Joint6 final_joints{};
  std::string reason;
};

using Rank = std::tuple<double, double, double, double, std::size_t>;

Rank CandidateRank(const CandidateEvaluation& evaluation) {
  return {evaluation.maximum_absolute_j6, evaluation.total_j6_travel,
          evaluation.maximum_other_joint_delta,
          evaluation.total_joint_travel, evaluation.semantic_index};
}

bool ConfigIsFinite(const J6ControlConfig& j6,
                    const TransferMotionConfig& transfer) {
  return std::isfinite(j6.center_deg) &&
         std::isfinite(j6.planning_limit_deg) &&
         std::isfinite(j6.hard_limit_deg) &&
         std::isfinite(j6.prediction_margin_deg) &&
         std::isfinite(j6.unwind_target_deg) &&
         std::isfinite(j6.feedback_timeout_sec) &&
         std::isfinite(transfer.max_joint_jump_deg) &&
         j6.planning_limit_deg > 0.0 && j6.hard_limit_deg > 0.0 &&
         j6.planning_limit_deg < j6.hard_limit_deg &&
         j6.prediction_margin_deg >= 0.0 &&
         j6.feedback_timeout_sec > 0.0 &&
         transfer.max_joint_jump_deg > 0.0;
}

CandidateEvaluation EvaluateCandidate(
    const J6ControlConfig& j6_config,
    const TransferMotionConfig& transfer_config,
    const Joint6& current_joints, const KinematicYawCandidate& candidate,
    std::size_t candidate_position) {
  CandidateEvaluation evaluation;
  evaluation.candidate_position = candidate_position;
  evaluation.semantic_index = candidate.semantic_index;
  evaluation.final_joints = current_joints;
  evaluation.minimum_j6 = current_joints[5];
  evaluation.maximum_j6 = current_joints[5];

  if (candidate.sampled_joints.empty()) {
    evaluation.reason = "candidate contains no joint samples";
    return evaluation;
  }

  const double center = DegToRad(j6_config.center_deg);
  const double planning_limit =
      EffectiveJ6PlanningLimitRad(j6_config);
  const double hard_limit = DegToRad(j6_config.hard_limit_deg);
  const double maximum_other_jump =
      DegToRad(transfer_config.max_joint_jump_deg);

  Joint6 previous = current_joints;
  const auto j6_within_limits = [&](double value) {
    const double absolute_from_center = std::abs(value - center);
    evaluation.maximum_absolute_j6 =
        std::max(evaluation.maximum_absolute_j6, absolute_from_center);
    if (absolute_from_center >= hard_limit) {
      evaluation.hard_limit = true;
      evaluation.reason = "candidate reaches the J6 hard limit";
      return false;
    }
    if (j6_config.safety_enabled &&
        absolute_from_center >= planning_limit) {
      evaluation.reason = "candidate leaves the J6 planning corridor";
      return false;
    }
    return true;
  };

  if (!j6_within_limits(previous[5])) {
    return evaluation;
  }

  for (const Joint6& raw_sample : candidate.sampled_joints) {
    if (!AllFinite(raw_sample)) {
      evaluation.reason = "candidate contains non-finite joint values";
      return evaluation;
    }
    Joint6 sample = raw_sample;
    sample[5] = UnwrapNear(previous[5], raw_sample[5]);
    if (!std::isfinite(sample[5]) || !j6_within_limits(sample[5])) {
      return evaluation;
    }

    evaluation.minimum_j6 = std::min(evaluation.minimum_j6, sample[5]);
    evaluation.maximum_j6 = std::max(evaluation.maximum_j6, sample[5]);
    const double j6_delta = std::abs(sample[5] - previous[5]);
    evaluation.total_j6_travel += j6_delta;
    evaluation.total_joint_travel += j6_delta;

    for (std::size_t joint = 0; joint < 5; ++joint) {
      const double delta = std::abs(sample[joint] - previous[joint]);
      evaluation.maximum_other_joint_delta =
          std::max(evaluation.maximum_other_joint_delta, delta);
      evaluation.total_joint_travel += delta;
      if (delta > maximum_other_jump) {
        evaluation.reason = "candidate exceeds maximum other-joint jump";
        return evaluation;
      }
    }
    previous = sample;
  }

  evaluation.safe = true;
  evaluation.final_joints = previous;
  return evaluation;
}

std::vector<CandidateEvaluation> EvaluateCandidates(
    const J6ControlConfig& j6_config,
    const TransferMotionConfig& transfer_config,
    const Joint6& current_joints,
    const std::vector<KinematicYawCandidate>& candidates) {
  std::vector<CandidateEvaluation> evaluations;
  const std::size_t candidate_count =
      j6_config.continuity_enabled ? candidates.size()
                                   : std::min<std::size_t>(1, candidates.size());
  evaluations.reserve(candidate_count);
  for (std::size_t i = 0; i < candidate_count; ++i) {
    evaluations.push_back(EvaluateCandidate(j6_config, transfer_config,
                                            current_joints, candidates[i], i));
  }
  return evaluations;
}

const CandidateEvaluation* BestSafe(
    const std::vector<CandidateEvaluation>& evaluations) {
  const CandidateEvaluation* best = nullptr;
  for (const CandidateEvaluation& evaluation : evaluations) {
    if (!evaluation.safe) {
      continue;
    }
    if (best == nullptr || CandidateRank(evaluation) < CandidateRank(*best)) {
      best = &evaluation;
    }
  }
  return best;
}

bool AnyHardLimit(const std::vector<CandidateEvaluation>& evaluations) {
  return std::any_of(evaluations.begin(), evaluations.end(),
                     [](const CandidateEvaluation& evaluation) {
                       return evaluation.hard_limit;
                     });
}

J6StepDecision Use(const CandidateEvaluation& evaluation) {
  J6StepDecision decision;
  decision.code = J6DecisionCode::kUseCandidate;
  decision.selected_index = evaluation.semantic_index;
  decision.selected_candidate_position = evaluation.candidate_position;
  decision.predicted_min_j6_rad = evaluation.minimum_j6;
  decision.predicted_max_j6_rad = evaluation.maximum_j6;
  decision.score = evaluation.maximum_absolute_j6;
  decision.reason = "selected safe J6 candidate";
  return decision;
}

}  // namespace

double EffectiveJ6PlanningLimitRad(const J6ControlConfig& config) {
  const double hard_limit = DegToRad(config.hard_limit_deg);
  if (!config.safety_enabled || !config.continuity_enabled) {
    return hard_limit;
  }
  const double margin_boundary = std::nextafter(
      hard_limit - DegToRad(config.prediction_margin_deg),
      std::numeric_limits<double>::infinity());
  return std::min(DegToRad(config.planning_limit_deg),
                  margin_boundary);
}

double UnwrapNear(double reference_rad, double wrapped_rad) {
  if (!std::isfinite(reference_rad) || !std::isfinite(wrapped_rad)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  double delta = std::fmod(wrapped_rad - reference_rad, 2.0 * kPi);
  if (delta > kPi) {
    delta -= 2.0 * kPi;
  }
  if (delta <= -kPi) {
    delta += 2.0 * kPi;
  }
  return reference_rad + delta;
}

JointTransferPlan PlanJointTransfer(
    const J6ControlConfig& j6_config,
    const TransferMotionConfig& transfer_config,
    const Joint6& current_joints,
    const Joint6& raw_lift_joints,
    const Joint6& raw_transfer_joints) {
  JointTransferPlan plan;
  if (!AllFinite(current_joints) || !AllFinite(raw_lift_joints) ||
      !AllFinite(raw_transfer_joints)) {
    plan.reason = "joint transfer contains non-finite values";
    return plan;
  }

  plan.lift_joints = raw_lift_joints;
  plan.lift_joints[5] =
      UnwrapNear(current_joints[5], raw_lift_joints[5]);
  plan.transfer_joints = raw_transfer_joints;
  plan.transfer_joints[5] =
      UnwrapNear(plan.lift_joints[5], raw_transfer_joints[5]);

  KinematicYawCandidate candidate;
  candidate.sampled_joints = {plan.lift_joints, plan.transfer_joints};
  const J6StepDecision decision = SelectJ6Step(
      j6_config, transfer_config, current_joints, true, 0.0, true,
      {candidate});
  if (decision.code != J6DecisionCode::kUseCandidate) {
    plan.reason = decision.reason;
    return plan;
  }

  plan.check_path = candidate.sampled_joints;
  plan.ok = true;
  plan.reason = "safe high-level joint transfer";
  return plan;
}

J6StepDecision SelectJ6Step(
    const J6ControlConfig& j6_config,
    const TransferMotionConfig& transfer_config,
    const Joint6& current_joints, bool feedback_available,
    double feedback_age_sec, bool carrying,
    const std::vector<KinematicYawCandidate>& candidates) {
  J6StepDecision failure;
  if (!ConfigIsFinite(j6_config, transfer_config) ||
      !AllFinite(current_joints) || !std::isfinite(feedback_age_sec) ||
      feedback_age_sec < 0.0) {
    failure.code = J6DecisionCode::kUnsafeFeedback;
    failure.reason = "J6 planner input or configuration is invalid";
    return failure;
  }
  if (j6_config.safety_enabled &&
      (!feedback_available ||
       feedback_age_sec > j6_config.feedback_timeout_sec)) {
    failure.code = J6DecisionCode::kUnsafeFeedback;
    failure.reason = feedback_available ? "J6 feedback is stale"
                                        : "J6 feedback is missing";
    return failure;
  }

  const double center = DegToRad(j6_config.center_deg);
  const double hard_limit = DegToRad(j6_config.hard_limit_deg);
  if (std::abs(current_joints[5] - center) >= hard_limit) {
    failure.code = J6DecisionCode::kHardLimit;
    failure.reason = "current J6 is at or beyond the hard limit";
    return failure;
  }

  const std::vector<CandidateEvaluation> evaluations = EvaluateCandidates(
      j6_config, transfer_config, current_joints, candidates);
  if (const CandidateEvaluation* best = BestSafe(evaluations)) {
    return Use(*best);
  }

  if (j6_config.continuity_enabled && !carrying &&
      j6_config.auto_unwind_enabled && !candidates.empty()) {
    Joint6 after_unwind = current_joints;
    after_unwind[5] = DegToRad(j6_config.unwind_target_deg);
    if (std::abs(after_unwind[5] - center) < hard_limit) {
      const std::vector<CandidateEvaluation> after_unwind_evaluations =
          EvaluateCandidates(j6_config, transfer_config, after_unwind,
                             candidates);
      if (BestSafe(after_unwind_evaluations) != nullptr) {
        failure.code = J6DecisionCode::kUnwindThenReplan;
        failure.reason = "unwind before suction, then replan this step";
        return failure;
      }
    }
  }

  if (AnyHardLimit(evaluations)) {
    failure.code = J6DecisionCode::kHardLimit;
    failure.reason = "all candidates are unsafe and one reaches hard limit";
    return failure;
  }
  failure.code = J6DecisionCode::kNoSafeCandidate;
  failure.reason = carrying
                       ? "no safe candidate while carrying; unwind forbidden"
                       : "no candidate stays inside configured limits";
  return failure;
}

J6StepDecision ValidateFrozenJ6Path(
    const J6ControlConfig& j6_config,
    const TransferMotionConfig& transfer_config,
    const Joint6& current_joints, bool feedback_available,
    double feedback_age_sec, const KinematicYawCandidate& frozen_path) {
  J6StepDecision failure;
  if (!ConfigIsFinite(j6_config, transfer_config) ||
      !AllFinite(current_joints) || !std::isfinite(feedback_age_sec) ||
      feedback_age_sec < 0.0) {
    failure.code = J6DecisionCode::kUnsafeFeedback;
    failure.reason = "J6 planner input or configuration is invalid";
    return failure;
  }
  if (j6_config.safety_enabled &&
      (!feedback_available ||
       feedback_age_sec > j6_config.feedback_timeout_sec)) {
    failure.code = J6DecisionCode::kUnsafeFeedback;
    failure.reason = feedback_available ? "J6 feedback is stale"
                                        : "J6 feedback is missing";
    return failure;
  }

  const double center = DegToRad(j6_config.center_deg);
  const double hard_limit = DegToRad(j6_config.hard_limit_deg);
  if (std::abs(current_joints[5] - center) >= hard_limit) {
    failure.code = J6DecisionCode::kHardLimit;
    failure.reason = "current J6 is at or beyond the hard limit";
    return failure;
  }

  const CandidateEvaluation evaluation = EvaluateCandidate(
      j6_config, transfer_config, current_joints, frozen_path, 0);
  if (evaluation.safe) {
    return Use(evaluation);
  }
  failure.code = evaluation.hard_limit ? J6DecisionCode::kHardLimit
                                       : J6DecisionCode::kNoSafeCandidate;
  failure.reason = evaluation.reason.empty()
                       ? "frozen path is unsafe from current feedback"
                       : evaluation.reason;
  return failure;
}

J6RunPlan PlanJ6Run(
    const J6ControlConfig& j6_config,
    const TransferMotionConfig& transfer_config,
    const Joint6& initial_joints, bool feedback_available,
    double feedback_age_sec,
    const std::vector<std::vector<KinematicYawCandidate>>& steps) {
  J6RunPlan plan;
  Joint6 current = initial_joints;
  for (std::size_t step_index = 0; step_index < steps.size(); ++step_index) {
    J6StepDecision decision = SelectJ6Step(
        j6_config, transfer_config, current, feedback_available,
        feedback_age_sec, false, steps[step_index]);
    bool unwind_before = false;
    if (decision.code == J6DecisionCode::kUnwindThenReplan) {
      current[5] = DegToRad(j6_config.unwind_target_deg);
      unwind_before = true;
      decision = SelectJ6Step(j6_config, transfer_config, current, true, 0.0,
                              false, steps[step_index]);
    }
    if (decision.code != J6DecisionCode::kUseCandidate) {
      std::ostringstream reason;
      reason << "step " << step_index << " rejected: " << decision.reason;
      plan.reason = reason.str();
      plan.predicted_final_joints = current;
      return plan;
    }

    const CandidateEvaluation selected = EvaluateCandidate(
        j6_config, transfer_config, current,
        steps[step_index][decision.selected_candidate_position],
        decision.selected_candidate_position);
    if (!selected.safe) {
      plan.reason = "selected candidate changed during deterministic replay";
      plan.predicted_final_joints = current;
      return plan;
    }
    current = selected.final_joints;
    PlannedJ6Step planned;
    planned.step_index = static_cast<int>(step_index);
    planned.unwind_before = unwind_before;
    planned.selected_index = decision.selected_index;
    planned.predicted_final_j6_rad = current[5];
    plan.steps.push_back(planned);
    feedback_available = true;
    feedback_age_sec = 0.0;
  }

  plan.ok = true;
  plan.predicted_final_joints = current;
  plan.reason = "all J6 steps are bounded";
  return plan;
}

}  // namespace letbe
