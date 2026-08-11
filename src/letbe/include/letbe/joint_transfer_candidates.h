#pragma once

#include <functional>
#include <string>
#include <vector>

#include "letbe/runtime_config.h"
#include "letbe/xarm_planning_client.h"

namespace letbe {

using IkCandidateSolver = std::function<IkResult(const Pose6&)>;
using FkCandidateSolver = std::function<FkResult(const Joint6&)>;

struct PreparedJointCandidates {
  std::vector<Joint6> candidates;
  int ik_calls = 0;
  int fk_calls = 0;
  std::string reason;
};

struct LiveJointSelection {
  bool use_joint_transfer = false;
  Joint6 target{};
  std::vector<Joint6> ranked_candidates;
  std::string reason;
};

bool JointSelectionStateIsUsable(const RobotStateSnapshot& state,
                                 double now_sec, double max_age_sec,
                                 std::string* reason);

PreparedJointCandidates PrepareJointCandidates(
    const Pose6& target, int attempts, const IkCandidateSolver& solve_ik,
    const FkCandidateSolver& solve_fk);

LiveJointSelection SelectLiveJointCandidate(
    const Joint6& live, const std::vector<Joint6>& candidates,
    const TransferMotionConfig& config);

}  // namespace letbe
