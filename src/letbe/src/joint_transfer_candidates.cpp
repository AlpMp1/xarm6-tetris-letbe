#include "letbe/joint_transfer_candidates.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <utility>

namespace letbe {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kJointLimitEpsilon = 1e-9;
constexpr double kDuplicateToleranceRad = 1e-5;
constexpr double kFkPositionToleranceMm = 0.5;
constexpr double kFkOrientationToleranceRad = 0.5 * kPi / 180.0;

template <typename Values>
bool AllFinite(const Values& values) {
  return std::all_of(values.begin(), values.end(),
                     [](double value) { return std::isfinite(value); });
}

double WrappedAngleDistance(double a, double b) {
  return std::abs(std::atan2(std::sin(a - b), std::cos(a - b)));
}

bool FkMatches(const Pose6& expected, const Pose6& actual) {
  if (!AllFinite(expected) || !AllFinite(actual)) {
    return false;
  }
  for (std::size_t i = 0; i < 3; ++i) {
    if (std::abs(expected[i] - actual[i]) > kFkPositionToleranceMm) {
      return false;
    }
  }
  for (std::size_t i = 3; i < 6; ++i) {
    if (WrappedAngleDistance(expected[i], actual[i]) >
        kFkOrientationToleranceRad) {
      return false;
    }
  }
  return true;
}

bool DuplicateOfAny(const Joint6& candidate,
                    const std::vector<Joint6>& existing) {
  for (const Joint6& item : existing) {
    bool duplicate = true;
    for (std::size_t i = 0; i < candidate.size(); ++i) {
      duplicate = duplicate &&
                  std::abs(candidate[i] - item[i]) < kDuplicateToleranceRad;
    }
    if (duplicate) {
      return true;
    }
  }
  return false;
}

double TotalTravel(const Joint6& live, const Joint6& target) {
  double total = 0.0;
  for (std::size_t i = 0; i < live.size(); ++i) {
    total += std::abs(target[i] - live[i]);
  }
  return total;
}

}  // namespace

bool JointSelectionStateIsUsable(const RobotStateSnapshot& state,
                                 double now_sec, double max_age_sec,
                                 std::string* reason) {
  auto reject = [reason](const std::string& message) {
    if (reason != nullptr) {
      *reason = message;
    }
    return false;
  };
  if (!state.available) {
    return reject("live joint feedback is unavailable");
  }
  const double age = now_sec - state.received_at_sec;
  if (!std::isfinite(now_sec) || !std::isfinite(max_age_sec) ||
      max_age_sec <= 0.0 || !std::isfinite(age) || age < 0.0 ||
      age > max_age_sec) {
    return reject("live joint feedback is stale");
  }
  if (state.error != 0) {
    return reject("robot controller has an active error");
  }
  if (state.state != 2) {
    return reject("robot is not idle at the transfer boundary");
  }
  if (!AllFinite(state.joints)) {
    return reject("live joint feedback is not finite");
  }
  if (reason != nullptr) {
    reason->clear();
  }
  return true;
}

PreparedJointCandidates PrepareJointCandidates(
    const Pose6& target, int attempts, const IkCandidateSolver& solve_ik,
    const FkCandidateSolver& solve_fk) {
  PreparedJointCandidates result;
  if (!AllFinite(target)) {
    result.reason = "target pose is not finite";
    return result;
  }
  if (attempts < 1 || !solve_ik || !solve_fk) {
    result.reason = "candidate solver is unavailable";
    return result;
  }

  for (int attempt = 0; attempt < attempts; ++attempt) {
    ++result.ik_calls;
    const IkResult ik = solve_ik(target);
    if (!ik.ok || !AllFinite(ik.joints)) {
      continue;
    }
    if (DuplicateOfAny(ik.joints, result.candidates)) {
      result.reason = "IK solver repeated the same branch; stopped retries";
      break;
    }
    ++result.fk_calls;
    const FkResult fk = solve_fk(ik.joints);
    if (!fk.ok || !FkMatches(target, fk.pose)) {
      continue;
    }
    result.candidates.push_back(ik.joints);
  }

  if (result.candidates.empty()) {
    result.reason = "no valid endpoint IK candidate; use Cartesian fallback";
  } else {
    std::ostringstream message;
    message << "prepared " << result.candidates.size()
            << " endpoint candidate(s)";
    result.reason = message.str();
  }
  return result;
}

LiveJointSelection SelectLiveJointCandidate(
    const Joint6& live, const std::vector<Joint6>& candidates,
    const TransferMotionConfig& config) {
  LiveJointSelection result;
  if (!AllFinite(live)) {
    result.reason = "live joints are not finite";
    return result;
  }
  const double other_limit = config.max_other_joint_jump_deg * kPi / 180.0;
  const double j6_limit = config.max_j6_jump_deg * kPi / 180.0;
  if (!std::isfinite(other_limit) || !std::isfinite(j6_limit) ||
      other_limit <= 0.0 || j6_limit <= 0.0) {
    result.reason = "joint jump limits are invalid";
    return result;
  }

  for (const Joint6& raw : candidates) {
    if (!AllFinite(raw)) {
      continue;
    }
    bool other_joints_safe = true;
    for (std::size_t joint = 0; joint < 5; ++joint) {
      if (std::abs(raw[joint] - live[joint]) > other_limit) {
        other_joints_safe = false;
        break;
      }
    }
    if (!other_joints_safe) {
      continue;
    }

    for (int turn = -1; turn <= 1; ++turn) {
      Joint6 normalized = raw;
      normalized[5] += static_cast<double>(turn) * kTwoPi;
      if (normalized[5] < -kTwoPi - kJointLimitEpsilon ||
          normalized[5] > kTwoPi + kJointLimitEpsilon ||
          std::abs(normalized[5] - live[5]) > j6_limit) {
        continue;
      }
      if (!DuplicateOfAny(normalized, result.ranked_candidates)) {
        result.ranked_candidates.push_back(normalized);
      }
    }
  }

  std::stable_sort(result.ranked_candidates.begin(),
                   result.ranked_candidates.end(),
                   [&](const Joint6& a, const Joint6& b) {
                     return TotalTravel(live, a) < TotalTravel(live, b);
                   });
  if (result.ranked_candidates.empty()) {
    result.reason = "no live-safe joint candidate; use Cartesian fallback";
    return result;
  }
  result.use_joint_transfer = true;
  result.target = result.ranked_candidates.front();
  result.reason = "selected nearest live-safe joint candidate";
  return result;
}

}  // namespace letbe
