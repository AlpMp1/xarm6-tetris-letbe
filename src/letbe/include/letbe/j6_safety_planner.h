#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "letbe/robot_state_snapshot.h"
#include "letbe/runtime_config.h"

namespace letbe {

struct KinematicYawCandidate {
  std::size_t semantic_index = 0;
  double pick_yaw_rad = 0.0;
  double place_yaw_rad = 0.0;
  std::vector<Joint6> sampled_joints;
  double path_length_mm = 0.0;
};

enum class J6DecisionCode {
  kUseCandidate,
  kUnwindThenReplan,
  kUnsafeFeedback,
  kNoSafeCandidate,
  kHardLimit,
};

struct J6StepDecision {
  J6DecisionCode code = J6DecisionCode::kNoSafeCandidate;
  std::size_t selected_index = 0;
  std::size_t selected_candidate_position = 0;
  double predicted_min_j6_rad = 0.0;
  double predicted_max_j6_rad = 0.0;
  double score = 0.0;
  std::string reason;
};

struct PlannedJ6Step {
  int step_index = 0;
  bool unwind_before = false;
  std::size_t selected_index = 0;
  double predicted_final_j6_rad = 0.0;
};

struct J6RunPlan {
  bool ok = false;
  std::vector<PlannedJ6Step> steps;
  Joint6 predicted_final_joints{};
  std::string reason;
};

double UnwrapNear(double reference_rad, double wrapped_rad);

J6StepDecision SelectJ6Step(
    const J6ControlConfig& j6_config,
    const TransferMotionConfig& transfer_config,
    const Joint6& current_joints, bool feedback_available,
    double feedback_age_sec, bool carrying,
    const std::vector<KinematicYawCandidate>& candidates);

J6RunPlan PlanJ6Run(
    const J6ControlConfig& j6_config,
    const TransferMotionConfig& transfer_config,
    const Joint6& initial_joints, bool feedback_available,
    double feedback_age_sec,
    const std::vector<std::vector<KinematicYawCandidate>>& steps);

}  // namespace letbe
