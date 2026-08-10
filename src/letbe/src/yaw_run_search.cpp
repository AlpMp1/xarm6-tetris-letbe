#include "letbe/yaw_run_search.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>
#include <tuple>
#include <utility>

#include "letbe/yaw_candidates.h"

namespace letbe {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDedupResolutionRad = 0.5 * kPi / 180.0;
constexpr std::size_t kSemanticTailLength = 4;

struct SearchNode {
  YawRunPlan plan;
  double terminal_yaw_rad = 0.0;
  std::size_t nonlegacy_count = 0;
};

auto Rank(const SearchNode& node, bool continuity_enabled) {
  return std::make_tuple(
      continuity_enabled ? 0u : node.nonlegacy_count,
      node.plan.maximum_proxy_abs_rad,
      node.plan.total_rotation_rad,
      node.plan.stable_indices);
}

std::string DedupKey(const SearchNode& node, std::size_t completed_steps) {
  std::ostringstream key;
  key << completed_steps << '|'
      << std::llround(node.terminal_yaw_rad / kDedupResolutionRad) << '|'
      << node.nonlegacy_count;
  const std::size_t tail_start =
      node.plan.stable_indices.size() > kSemanticTailLength
          ? node.plan.stable_indices.size() - kSemanticTailLength
          : 0;
  for (std::size_t index = tail_start;
       index < node.plan.stable_indices.size(); ++index) {
    key << '|' << node.plan.stable_indices[index];
  }
  return key.str();
}

bool FiniteCommand(const RobotCommand& command) {
  if (!std::isfinite(command.pick_yaw_rad) ||
      !std::isfinite(command.place_compensation_yaw_deg) ||
      command.yaw_candidates.empty()) {
    return false;
  }
  return std::all_of(
      command.yaw_candidates.begin(), command.yaw_candidates.end(),
      [](const YawPlacementCandidate& candidate) {
        return std::isfinite(candidate.relative_place_yaw_rad) &&
               std::isfinite(candidate.equivalence_delta_rad);
      });
}

}  // namespace

std::vector<YawRunPlan> SearchYawRuns(
    const std::vector<RobotCommand>& commands,
    double initial_yaw_rad,
    bool continuity_enabled,
    std::size_t max_plans,
    std::size_t beam_width) {
  if (!std::isfinite(initial_yaw_rad) || max_plans == 0 ||
      beam_width == 0 ||
      !std::all_of(commands.begin(), commands.end(), FiniteCommand)) {
    return {};
  }

  SearchNode initial;
  initial.terminal_yaw_rad = NormalizeYaw(initial_yaw_rad);
  initial.plan.maximum_proxy_abs_rad =
      std::abs(initial.terminal_yaw_rad);
  std::vector<SearchNode> beam{initial};

  for (std::size_t command_index = 0;
       command_index < commands.size(); ++command_index) {
    const RobotCommand& command = commands[command_index];
    std::vector<SearchNode> expanded;
    expanded.reserve(beam.size() * command.yaw_candidates.size());
    for (const SearchNode& node : beam) {
      for (std::size_t semantic_index = 0;
           semantic_index < command.yaw_candidates.size();
           ++semantic_index) {
        const YawPlacementCandidate& semantic =
            command.yaw_candidates[semantic_index];
        SearchNode candidate = node;

        YawRunOption option;
        option.semantic_index = semantic_index;
        option.pick_yaw_rad = continuity_enabled
                                  ? node.terminal_yaw_rad
                                  : NormalizeYaw(command.pick_yaw_rad);
        option.place_yaw_rad = NormalizeYaw(
            option.pick_yaw_rad + semantic.relative_place_yaw_rad +
            command.place_compensation_yaw_deg * kPi / 180.0);
        option.equivalence_delta_rad = semantic.equivalence_delta_rad;

        candidate.plan.total_rotation_rad += std::abs(ShortestYawDelta(
            node.terminal_yaw_rad, option.pick_yaw_rad));
        candidate.plan.total_rotation_rad += std::abs(ShortestYawDelta(
            option.pick_yaw_rad, option.place_yaw_rad));
        candidate.plan.maximum_proxy_abs_rad = std::max(
            candidate.plan.maximum_proxy_abs_rad,
            std::max(std::abs(option.pick_yaw_rad),
                     std::abs(option.place_yaw_rad)));
        candidate.plan.steps.push_back(option);
        candidate.plan.stable_indices.push_back(semantic_index);
        candidate.terminal_yaw_rad = option.place_yaw_rad;
        candidate.nonlegacy_count += semantic_index == 0 ? 0u : 1u;
        expanded.push_back(std::move(candidate));
      }
    }

    std::stable_sort(
        expanded.begin(), expanded.end(),
        [continuity_enabled](const SearchNode& left,
                             const SearchNode& right) {
          return Rank(left, continuity_enabled) <
                 Rank(right, continuity_enabled);
        });
    std::set<std::string> seen;
    beam.clear();
    for (SearchNode& candidate : expanded) {
      if (!seen.insert(DedupKey(candidate, command_index + 1)).second) {
        continue;
      }
      beam.push_back(std::move(candidate));
      if (beam.size() == beam_width) {
        break;
      }
    }
    if (beam.empty()) {
      return {};
    }
  }

  const std::size_t result_count = std::min(max_plans, beam.size());
  std::vector<YawRunPlan> result;
  result.reserve(result_count);
  for (std::size_t index = 0; index < result_count; ++index) {
    result.push_back(std::move(beam[index].plan));
  }
  return result;
}

}  // namespace letbe
