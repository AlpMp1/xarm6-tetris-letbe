#include "letbe/j6_run_search.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>
#include <tuple>
#include <utility>

namespace letbe {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDedupResolutionRad = 0.5 * kPi / 180.0;

bool FinitePose(const Pose6& pose) {
  return std::all_of(pose.begin(), pose.end(),
                     [](double value) { return std::isfinite(value); });
}

bool FiniteJoints(const Joint6& joints) {
  return std::all_of(joints.begin(), joints.end(),
                     [](double value) { return std::isfinite(value); });
}

bool ValidTransition(const J6RunTransition& transition) {
  if (!FinitePose(transition.final_pose) ||
      !FiniteJoints(transition.final_joints) ||
      transition.checked_path.empty() ||
      !std::isfinite(transition.maximum_absolute_j6_rad) ||
      !std::isfinite(transition.j6_travel_rad) ||
      !std::isfinite(transition.joint_travel_rad) ||
      transition.maximum_absolute_j6_rad < 0.0 ||
      transition.j6_travel_rad < 0.0 ||
      transition.joint_travel_rad < 0.0) {
    return false;
  }
  return std::all_of(transition.checked_path.begin(),
                     transition.checked_path.end(), FiniteJoints);
}

struct SearchNode {
  J6RunSearchState state;
  std::vector<J6RunTransition> steps;
  std::vector<std::size_t> semantic_indices;
};

auto Rank(const SearchNode& node) {
  return std::tie(node.state.cartesian_fallback_count,
                  node.state.unwind_count,
                  node.state.maximum_absolute_j6_rad,
                  node.state.total_j6_travel_rad,
                  node.state.total_joint_travel_rad,
                  node.semantic_indices);
}

std::string DedupKey(const SearchNode& node) {
  std::ostringstream key;
  key << node.state.next_step << '|';
  if (!node.steps.empty()) {
    key << node.steps.back().command.transfer_mode;
  }
  for (const double joint : node.state.joints) {
    key << '|' << std::llround(joint / kDedupResolutionRad);
  }
  return key.str();
}

std::string FailureReason(std::size_t layer,
                          const std::vector<std::string>& reasons) {
  std::ostringstream out;
  out << "step " << layer << " has no valid transition";
  std::set<std::string> unique;
  for (const std::string& reason : reasons) {
    if (!reason.empty()) {
      unique.insert(reason);
    }
  }
  for (const std::string& reason : unique) {
    out << (reason == *unique.begin() ? ": " : "; ") << reason;
  }
  return out.str();
}

}  // namespace

bool FrozenStartRequiresRecheck(const Joint6& planned_start,
                                const Joint6& live_start,
                                double tolerance_rad) {
  if (!FiniteJoints(planned_start) || !FiniteJoints(live_start) ||
      !std::isfinite(tolerance_rad) || tolerance_rad <= 0.0) {
    return true;
  }
  for (std::size_t joint = 0; joint < 5; ++joint) {
    if (std::abs(live_start[joint] - planned_start[joint]) >
        tolerance_rad) {
      return true;
    }
  }
  const double wrapped_j6_delta = std::atan2(
      std::sin(live_start[5] - planned_start[5]),
      std::cos(live_start[5] - planned_start[5]));
  return std::abs(wrapped_j6_delta) > tolerance_rad;
}

FrozenJ6RunPlan SearchJ6Run(
    const Pose6& initial_pose, const Joint6& initial_joints,
    std::size_t command_count, std::size_t beam_width,
    const J6RunTransitionExpander& expand,
    const J6RunProgressCallback& progress) {
  FrozenJ6RunPlan result;
  result.final_state.pose = initial_pose;
  result.final_state.joints = initial_joints;

  if (beam_width == 0 || !expand || !FinitePose(initial_pose) ||
      !FiniteJoints(initial_joints)) {
    result.reason = "J6 run search input is invalid";
    return result;
  }
  if (command_count == 0) {
    result.ok = true;
    result.reason = "empty J6 run is valid";
    return result;
  }

  SearchNode initial;
  initial.state = result.final_state;
  std::vector<SearchNode> beam{initial};

  for (std::size_t layer = 0; layer < command_count; ++layer) {
    std::vector<SearchNode> next;
    std::vector<std::string> rejection_reasons;
    for (const SearchNode& node : beam) {
      ++result.expanded_states;
      const J6RunExpansion expansion = expand(layer, node.state);
      rejection_reasons.insert(rejection_reasons.end(),
                               expansion.rejection_reasons.begin(),
                               expansion.rejection_reasons.end());
      for (const J6RunTransition& transition : expansion.transitions) {
        if (!ValidTransition(transition)) {
          rejection_reasons.push_back("transition is invalid or non-finite");
          continue;
        }
        SearchNode candidate = node;
        candidate.steps.push_back(transition);
        candidate.semantic_indices.push_back(transition.semantic_index);
        candidate.state.next_step = layer + 1;
        candidate.state.pose = transition.final_pose;
        candidate.state.joints = transition.final_joints;
        candidate.state.unwind_count += transition.unwind_before ? 1u : 0u;
        candidate.state.cartesian_fallback_count +=
            transition.cartesian_fallback ? 1u : 0u;
        candidate.state.maximum_absolute_j6_rad = std::max(
            candidate.state.maximum_absolute_j6_rad,
            transition.maximum_absolute_j6_rad);
        candidate.state.total_j6_travel_rad += transition.j6_travel_rad;
        candidate.state.total_joint_travel_rad +=
            transition.joint_travel_rad;
        next.push_back(std::move(candidate));
      }
    }

    if (next.empty()) {
      result.deepest_step = layer;
      result.reason = FailureReason(layer, rejection_reasons);
      return result;
    }

    std::stable_sort(next.begin(), next.end(),
                     [](const SearchNode& left, const SearchNode& right) {
                       return Rank(left) < Rank(right);
                     });
    std::set<std::string> seen;
    beam.clear();
    for (SearchNode& candidate : next) {
      if (!seen.insert(DedupKey(candidate)).second) {
        continue;
      }
      beam.push_back(std::move(candidate));
      if (beam.size() == beam_width) {
        break;
      }
    }

    if (progress) {
      progress(layer + 1, command_count, result.expanded_states);
    }
  }

  result.ok = true;
  result.steps = std::move(beam.front().steps);
  result.final_state = beam.front().state;
  result.deepest_step = command_count;
  result.reason = "complete J6 run found";
  return result;
}

}  // namespace letbe
