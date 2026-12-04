#include "letbe/vision_pipeline.h"

#include "letbe/yaw_candidates.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <utility>
#include <vector>

namespace letbe {

bool ResolvePlaceRobotPoint(
    const AppConfig& config,
    const calibration::TrayGridResult* tray,
    const cv::Point2d& place_board,
    cv::Point2d* place_mm,
    cv::Point2d* tray_pixel,
    std::string* error) {
  if (place_mm == nullptr) {
    if (error != nullptr) {
      *error = "place_mm pointer is null";
    }
    return false;
  }

  if (!config.execution.use_visual_tray) {
    *place_mm = ApplyPlanarTransform(config.calibration.place_transform,
                                    place_board.x, place_board.y);
    if (!IsFinitePoint(*place_mm)) {
      if (error != nullptr) {
        *error = "place_transform produced a non-finite robot point";
      }
      return false;
    }
    return true;
  }

  if (tray == nullptr) {
    if (error != nullptr) {
      *error = "visual tray grid is missing";
    }
    return false;
  }
  if (!tray->ok) {
    if (error != nullptr) {
      *error = "visual tray grid failed: " + tray->status;
    }
    return false;
  }

  cv::Point2d pixel;
  std::string map_error;
  // Strategy board: x=0..13, y=0..9. Tray detector: x=0..9,
  // y=0..13. The physical axes therefore swap here and nowhere else.
  if (!calibration::MapTrayGridPoint(*tray, place_board.y, place_board.x,
                                     &pixel, &map_error)) {
    if (error != nullptr) {
      *error = "visual tray mapping failed: " + map_error;
    }
    return false;
  }
  const cv::Point2d robot = ApplyPlanarTransform(
      config.calibration.pick_transform, pixel.x, pixel.y);
  if (!IsFinitePoint(robot)) {
    if (error != nullptr) {
      *error = "pick_transform produced a non-finite visual tray robot point";
    }
    return false;
  }
  *place_mm = robot;
  if (tray_pixel != nullptr) {
    *tray_pixel = pixel;
  }
  return true;
}

namespace {

double DistanceMm(const cv::Point2d& a, const cv::Point2d& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

double InitialYaw(const AppConfig& config) {
  if (config.execution.prepare_arm_before_vision &&
      config.execution.standby_pose.size() >= 6) {
    return NormalizeYaw(config.execution.standby_pose[5]);
  }
  return NormalizeYaw(config.move_service.pick_yaw_rad);
}

cv::Point2d InitialPositionForContinuity(const AppConfig& config) {
  if (config.execution.prepare_arm_before_vision &&
      config.execution.standby_pose.size() >= 2) {
    return cv::Point2d(config.execution.standby_pose[0],
                       config.execution.standby_pose[1]);
  }
  return cv::Point2d();
}

struct TargetEntry {
  Target target;
  int pool_index = 0;
};

struct PathTotals {
  double translation_mm = 0.0;
  double rotation_rad = 0.0;
  double score = 0.0;
};

bool CompareTargetsByPosition(const TargetEntry& lhs, const TargetEntry& rhs) {
  if (lhs.target.pick_point.y == rhs.target.pick_point.y) {
    return lhs.target.pick_point.x < rhs.target.pick_point.x;
  }
  return lhs.target.pick_point.y < rhs.target.pick_point.y;
}

std::map<PieceColor, std::vector<TargetEntry>> BuildTargetPools(
    const std::map<PieceColor, std::vector<Target>>& targets_by_color,
    bool sort_targets_by_position) {
  std::map<PieceColor, std::vector<TargetEntry>> pools;
  for (const auto& item : targets_by_color) {
    auto& entries = pools[item.first];
    entries.reserve(item.second.size());
    for (size_t index = 0; index < item.second.size(); ++index) {
      entries.push_back(TargetEntry{item.second[index], static_cast<int>(index)});
    }
    if (sort_targets_by_position) {
      std::sort(entries.begin(), entries.end(), CompareTargetsByPosition);
      for (size_t index = 0; index < entries.size(); ++index) {
        entries[index].pool_index = static_cast<int>(index);
      }
    }
  }
  return pools;
}

double SafePositive(double value, double fallback) {
  return value > 1e-9 ? value : fallback;
}

double WeightedPathScore(double translation_mm,
                         double rotation_rad,
                         const PathOptimizationConfig& config) {
  const double translation_norm = SafePositive(config.translation_norm_mm, 300.0);
  const double rotation_norm = SafePositive(config.rotation_norm_rad, CV_PI / 2.0);
  const double translation_weight = std::max(0.0, config.translation_weight);
  const double rotation_weight = std::max(0.0, config.rotation_weight);
  return translation_weight * (translation_mm / translation_norm) +
         rotation_weight * (rotation_rad / rotation_norm);
}

PathTotals SumPathTotals(const std::vector<RobotCommand>& commands) {
  PathTotals totals;
  for (const RobotCommand& command : commands) {
    totals.translation_mm += command.path_translation_mm;
    totals.rotation_rad += command.path_rotation_rad;
    totals.score += command.path_score;
  }
  return totals;
}

bool BuildCommandForPair(const AppConfig& config,
                         const calibration::TrayGridResult* tray,
                         const PlacementStep& placement,
                         int placement_index,
                         const TargetEntry& target_entry,
                         int execution_step_index,
                         const cv::Point2d& previous_xy,
                         double previous_yaw,
                         RobotCommand* command,
                         std::string* error) {
  if (command == nullptr) {
    if (error != nullptr) {
      *error = "command pointer is null";
    }
    return false;
  }

  const Target& target = target_entry.target;
  cv::Point2d pick_mm = ApplyPlanarTransform(config.calibration.pick_transform,
                                             target.pick_point.x,
                                             target.pick_point.y);
  pick_mm.x += PickXOffsetMmForColor(config.execution, target.color);
  if (!IsFinitePoint(pick_mm)) {
    if (error != nullptr) {
      *error = "pick_transform produced a non-finite robot point";
    }
    return false;
  }

  const double legacy_pick_yaw = NormalizeYaw(config.move_service.pick_yaw_rad);
  const double place_yaw =
      NormalizeYaw(target.yaw - placement.way * CV_PI / 2.0 + CV_PI);
  const cv::Point2d raw_place_board(placement.board_x, placement.board_y);
  std::vector<YawPlacementCandidate> semantic_candidates =
      GenerateYawPlacementCandidates(config, placement, target.color,
                                     place_yaw, legacy_pick_yaw);
  if (semantic_candidates.empty()) {
    if (error != nullptr) {
      *error = "no semantic yaw candidate was generated";
    }
    return false;
  }

  std::size_t preferred_index = 0;
  double preferred_cost = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < semantic_candidates.size(); ++i) {
    const double cost =
        std::abs(semantic_candidates[i].relative_place_yaw_rad);
    if (cost < preferred_cost) {
      preferred_cost = cost;
      preferred_index = i;
    }
  }

  std::vector<YawPlacementCandidate> resolved_candidates;
  YawPlacementCandidate preferred_candidate;
  bool preferred_resolved = false;
  for (std::size_t i = 0; i < semantic_candidates.size(); ++i) {
    YawPlacementCandidate candidate = semantic_candidates[i];
    std::string resolve_error;
    if (!ResolvePlaceRobotPoint(config, tray, candidate.place_board,
                                &candidate.place_mm, nullptr,
                                &resolve_error)) {
      if (i == preferred_index) {
        if (error != nullptr) {
          *error = resolve_error;
        }
        return false;
      }
      continue;
    }
    if (i == preferred_index) {
      preferred_candidate = candidate;
      preferred_resolved = true;
    }
    resolved_candidates.push_back(candidate);
  }
  if (!preferred_resolved) {
    if (error != nullptr) {
      *error = "preferred semantic yaw candidate could not be resolved";
    }
    return false;
  }

  const double relative_place_yaw =
      preferred_candidate.relative_place_yaw_rad;
  const double legacy_selected_place_yaw =
      NormalizeYaw(legacy_pick_yaw + relative_place_yaw);
  const double yaw_equivalence_delta =
      preferred_candidate.equivalence_delta_rad;
  const cv::Point2d place_board = preferred_candidate.place_board;
  const cv::Point2d place_mm = preferred_candidate.place_mm;
  const bool place_reference_adjusted =
      preferred_candidate.place_reference_adjusted;

  const double selected_place_yaw = legacy_selected_place_yaw;
  const double pick_yaw = legacy_pick_yaw;

  const double translation_mm =
      DistanceMm(previous_xy, pick_mm) + DistanceMm(pick_mm, place_mm);
  const double rotation_rad =
      std::abs(ShortestYawDelta(previous_yaw, pick_yaw)) +
      std::abs(ShortestYawDelta(pick_yaw, selected_place_yaw));
  const double score =
      WeightedPathScore(translation_mm, rotation_rad, config.path_optimization);

  *command = RobotCommand();
  command->step_index = execution_step_index;
  command->original_placement_index = placement_index;
  command->target_pool_index = target_entry.pool_index;
  command->placement = placement;
  command->target = target;
  command->pick_mm = pick_mm;
  command->raw_place_board = raw_place_board;
  command->place_board = place_board;
  command->place_mm = place_mm;
  command->pick_yaw_rad = pick_yaw;
  command->place_yaw_rad = selected_place_yaw;
  command->raw_place_yaw_rad = place_yaw;
  command->place_yaw_equivalence_delta_rad = yaw_equivalence_delta;
  command->previous_yaw_rad = previous_yaw;
  command->yaw_delta_total_rad =
      ShortestYawDelta(previous_yaw, selected_place_yaw);
  command->path_translation_mm = translation_mm;
  command->path_rotation_rad = rotation_rad;
  command->path_score = score;
  command->yaw_candidates = std::move(resolved_candidates);
  command->place_reference_adjusted = place_reference_adjusted;
  return true;
}

}  // namespace

VisionGateSummary EvaluateVisionExecutionGate(
    const std::map<PieceColor, std::vector<Target>>& targets_by_color,
    int expected_targets,
    bool refinement_enabled) {
  VisionGateSummary summary;
  summary.expected_targets = expected_targets;

  PieceColor first_failure_color = PieceColor::UNKNOWN;
  TopFaceFailureCode first_failure_code = TopFaceFailureCode::kNotAttempted;
  bool have_failure = false;
  for (PieceColor color : ManagedPieceColors()) {
    const auto it = targets_by_color.find(color);
    if (it == targets_by_color.end()) {
      continue;
    }
    for (const Target& target : it->second) {
      ++summary.total_targets;
      if (target.top_face.attempted) {
        ++summary.refinement_attempted;
      }
      if (target.top_face.success) {
        ++summary.refinement_succeeded;
      } else {
        ++summary.refinement_failed;
        if (!have_failure) {
          have_failure = true;
          first_failure_color = color;
          first_failure_code = target.top_face.failure_code;
        }
      }
    }
  }

  if (!refinement_enabled) {
    summary.block_reason = "TOP_FACE_REFINEMENT_DISABLED";
    return summary;
  }
  if (summary.total_targets != expected_targets) {
    summary.block_reason =
        "TARGET_COUNT_MISMATCH:" + std::to_string(summary.total_targets) +
        "/" + std::to_string(expected_targets);
    return summary;
  }
  if (have_failure) {
    summary.block_reason =
        "TOP_FACE_REFINEMENT_FAILED:" +
        PieceColorToString(first_failure_color) + ":" +
        ToCString(first_failure_code);
    return summary;
  }

  summary.ready = true;
  return summary;
}

VisionPipeline::VisionPipeline(const AppConfig& config)
    : config_(config), detector_(config.vision, config.strategy) {}

bool VisionPipeline::Initialize(std::string* error) {
  return strategy_solver_.LoadTemplate(config_.strategy.template_path, error);
}

bool VisionPipeline::ProcessDetectionsOnly(const cv::Mat& frame,
                                           VisionResult* result,
                                           std::string* error) const {
  if (result == nullptr) {
    if (error != nullptr) {
      *error = "result pointer is null";
    }
    return false;
  }
  result->execution_ready = false;
  if (frame.empty()) {
    if (error != nullptr) {
      *error = "input frame is empty";
    }
    return false;
  }

  *result = VisionResult();
  result->raw_image = frame.clone();
  cv::Mat working = frame.clone();
  if (config_.vision.mirror_image) {
    cv::flip(working, working, 1);
  }
  result->working_image = working.clone();

  BuildBinaryArtifacts(working, result);
  result->top_face_mask = cv::Mat::zeros(result->binary_mask.size(), CV_8UC1);
  result->annotated = working.clone();
  result->targets_by_color =
      detector_.Detect(result->binary_mask, working, &result->annotated,
                       &result->top_face_mask);

  if (config_.vision.sort_targets_by_position) {
    SortTargets(&result->targets_by_color);
  }
  result->gate = EvaluateVisionExecutionGate(
      result->targets_by_color, config_.vision.expected_total_targets,
      config_.vision.top_face_refine.enabled);
  result->total_targets = result->gate.total_targets;

  int line = 0;
  cv::putText(result->annotated,
              "draft total=" + std::to_string(result->total_targets) + "/" +
                  std::to_string(config_.vision.expected_total_targets),
              cv::Point(20, 30 + line * 20), cv::FONT_HERSHEY_SIMPLEX, 0.55,
              cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
  ++line;
  for (PieceColor color : ManagedPieceColors()) {
    const auto it = result->targets_by_color.find(color);
    const int count = it == result->targets_by_color.end()
                          ? 0
                          : static_cast<int>(it->second.size());
    cv::putText(result->annotated,
                PieceColorToString(color) + "=" + std::to_string(count),
                cv::Point(20, 30 + line * 20), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
    ++line;
  }

  result->placements.clear();
  result->commands.clear();
  result->execution_ready = false;
  return true;
}

bool VisionPipeline::Process(const cv::Mat& frame, VisionResult* result, std::string* error) const {
  if (result == nullptr) {
    if (error != nullptr) {
      *error = "result pointer is null";
    }
    return false;
  }
  if (!ProcessDetectionsOnly(frame, result, error)) {
    return false;
  }
  return CompleteRequiredPlanning(result, error);
}

bool VisionPipeline::CompleteRequiredPlanning(VisionResult* result,
                                              std::string* error) const {
  if (result == nullptr) {
    if (error != nullptr) {
      *error = "result pointer is null";
    }
    return false;
  }
  result->execution_ready = false;
  if (result->working_image.empty()) {
    if (error != nullptr) {
      *error = "working image is empty";
    }
    return false;
  }
  if (config_.vision.sort_targets_by_position) {
    SortTargets(&result->targets_by_color);
  }
  result->gate = EvaluateVisionExecutionGate(
      result->targets_by_color, config_.vision.expected_total_targets,
      config_.vision.top_face_refine.enabled);
  result->total_targets = result->gate.total_targets;

  int line = 0;
  if (!result->annotated.empty()) {
    cv::putText(result->annotated,
                "total=" + std::to_string(result->total_targets) + "/" +
                    std::to_string(config_.vision.expected_total_targets),
                cv::Point(20, 30 + line * 20), cv::FONT_HERSHEY_SIMPLEX,
                0.55, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
    ++line;
    for (PieceColor color : ManagedPieceColors()) {
      const auto it = result->targets_by_color.find(color);
      const int count = it == result->targets_by_color.end()
                            ? 0
                            : static_cast<int>(it->second.size());
      cv::putText(result->annotated,
                  PieceColorToString(color) + "=" + std::to_string(count),
                  cv::Point(20, 30 + line * 20), cv::FONT_HERSHEY_SIMPLEX,
                  0.5, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
      ++line;
    }
  }

  calibration::TrayGridResult tray;
  const bool tray_ready = PrepareTrayForFrame(result->working_image, result, &tray);
  if (!tray_ready) {
    result->gate.ready = false;
    result->gate.block_reason = "TRAY_GRID_FAILED:" + result->tray_status;
  }

  if (!result->gate.ready) {
    result->execution_ready = false;
    result->placements.clear();
    result->commands.clear();
    return true;
  }

  std::array<int, 7> counts = {};
  for (PieceColor color : ManagedPieceColors()) {
    const int color_index = PieceColorToIndex(color);
    const auto it = result->targets_by_color.find(color);
    counts[static_cast<size_t>(color_index)] =
        it == result->targets_by_color.end() ? 0 : static_cast<int>(it->second.size());
  }

  if (!strategy_solver_.Solve(counts, config_.strategy, &result->placements, error)) {
    return false;
  }
  if (!strategy_solver_.ValidateSupportSequence(result->placements, error)) {
    return false;
  }

  if (config_.strategy.expected_commands > 0 &&
      static_cast<int>(result->placements.size()) != config_.strategy.expected_commands) {
    if (error != nullptr) {
      std::ostringstream oss;
      oss << "unexpected placement count: got " << result->placements.size()
          << ", expected " << config_.strategy.expected_commands;
      *error = oss.str();
    }
    return false;
  }

  if (!BuildCommands(*result,
                     config_.execution.use_visual_tray ? &tray : nullptr,
                     &result->commands,
                     &result->path_optimization, true, error)) {
    return false;
  }

  result->execution_ready = true;
  return true;
}

bool VisionPipeline::ProcessAdvanced(
    const cv::Mat& frame,
    int expected_total_targets,
    const std::vector<PieceColor>& color_order,
    VisionResult* result,
    std::string* error) const {
  if (result == nullptr) {
    if (error != nullptr) {
      *error = "result pointer is null";
    }
    return false;
  }
  result->execution_ready = false;
  if (frame.empty()) {
    if (error != nullptr) {
      *error = "input frame is empty";
    }
    return false;
  }

  if (!ProcessDetectionsOnly(frame, result, error)) {
    return false;
  }
  return CompleteAdvancedPlanning(result, expected_total_targets, color_order,
                                  error);
}

bool VisionPipeline::CompleteAdvancedPlanning(
    VisionResult* result,
    int expected_total_targets,
    const std::vector<PieceColor>& color_order,
    std::string* error) const {
  if (result == nullptr) {
    if (error != nullptr) {
      *error = "result pointer is null";
    }
    return false;
  }
  result->execution_ready = false;
  if (result->working_image.empty()) {
    if (error != nullptr) {
      *error = "working image is empty";
    }
    return false;
  }
  if (config_.vision.sort_targets_by_position) {
    SortTargets(&result->targets_by_color);
  }
  result->gate = EvaluateVisionExecutionGate(
      result->targets_by_color, expected_total_targets,
      config_.vision.top_face_refine.enabled);
  result->total_targets = result->gate.total_targets;

  int line = 0;
  if (!result->annotated.empty()) {
    cv::putText(result->annotated,
                "ADV total=" + std::to_string(result->total_targets) + "/" +
                    std::to_string(expected_total_targets),
                cv::Point(20, 30 + line * 20), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                cv::Scalar(0, 255, 255), 1, cv::LINE_AA);
    ++line;
    for (PieceColor color : ManagedPieceColors()) {
      const auto it = result->targets_by_color.find(color);
      const int count =
          it == result->targets_by_color.end()
              ? 0
              : static_cast<int>(it->second.size());
      cv::putText(result->annotated,
                  PieceColorToString(color) + "=" + std::to_string(count),
                  cv::Point(20, 30 + line * 20), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                  cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
      ++line;
    }
  }

  calibration::TrayGridResult tray;
  const bool tray_ready =
      PrepareTrayForFrame(result->working_image, result, &tray);
  if (!tray_ready) {
    result->gate.ready = false;
    result->gate.block_reason = "TRAY_GRID_FAILED:" + result->tray_status;
  }

  if (!result->gate.ready) {
    result->execution_ready = false;
    result->placements.clear();
    result->commands.clear();
    return true;
  }

  std::array<int, 7> counts = {};
  for (PieceColor color : ManagedPieceColors()) {
    const int color_index = PieceColorToIndex(color);
    const auto it = result->targets_by_color.find(color);
    counts[static_cast<size_t>(color_index)] =
        it == result->targets_by_color.end()
            ? 0
            : static_cast<int>(it->second.size());
  }

  if (!strategy_solver_.SolveAdvanced(counts, color_order, config_.strategy,
                                      &result->placements, error)) {
    return false;
  }
  if (!strategy_solver_.ValidateSupportSequence(result->placements, error)) {
    return false;
  }

  if (!BuildCommands(*result,
                     config_.execution.use_visual_tray ? &tray : nullptr,
                     &result->commands,
                     &result->path_optimization, true, error)) {
    return false;
  }
  result->execution_ready = true;
  return true;
}

cv::Mat VisionPipeline::RunKMeans(const cv::Mat& frame) const {
  cv::Mat samples(frame.rows * frame.cols, 3, CV_32F);
  for (int y = 0; y < frame.rows; ++y) {
    for (int x = 0; x < frame.cols; ++x) {
      const cv::Vec3b pixel = frame.at<cv::Vec3b>(y, x);
      const int row = y * frame.cols + x;
      samples.at<float>(row, 0) = pixel[0];
      samples.at<float>(row, 1) = pixel[1];
      samples.at<float>(row, 2) = pixel[2];
    }
  }

  cv::Mat labels;
  cv::Mat centers;
  cv::kmeans(samples, config_.vision.kmeans_clusters, labels,
             cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 10,
                              1.0),
             config_.vision.kmeans_attempts, cv::KMEANS_PP_CENTERS, centers);

  cv::Mat clustered(frame.size(), frame.type());
  for (int y = 0; y < frame.rows; ++y) {
    for (int x = 0; x < frame.cols; ++x) {
      const int index = y * frame.cols + x;
      const int cluster_id = labels.at<int>(index, 0);
      cv::Vec3b& pixel = clustered.at<cv::Vec3b>(y, x);
      pixel[0] = static_cast<unsigned char>(centers.at<float>(cluster_id, 0));
      pixel[1] = static_cast<unsigned char>(centers.at<float>(cluster_id, 1));
      pixel[2] = static_cast<unsigned char>(centers.at<float>(cluster_id, 2));
    }
  }
  return clustered;
}

void VisionPipeline::BuildBinaryArtifacts(const cv::Mat& frame,
                                          VisionResult* result) const {
  if (result == nullptr) {
    return;
  }
  result->preprocessed_image =
      config_.vision.use_kmeans ? RunKMeans(frame) : frame.clone();
  cv::cvtColor(result->preprocessed_image, result->gray_image,
               cv::COLOR_BGR2GRAY);
  cv::threshold(result->gray_image, result->otsu_mask, 0, 255,
                cv::THRESH_BINARY | cv::THRESH_OTSU);
  cv::bitwise_not(result->otsu_mask, result->inverted_mask);
  result->binary_mask = result->inverted_mask.clone();
  if (config_.vision.erode_kernel_size > 0) {
    const cv::Mat kernel = cv::getStructuringElement(
        cv::MORPH_RECT,
        cv::Size(config_.vision.erode_kernel_size,
                 config_.vision.erode_kernel_size));
    cv::morphologyEx(result->binary_mask, result->binary_mask,
                     cv::MORPH_ERODE, kernel);
  }
}

cv::Mat VisionPipeline::BuildBinaryMask(const cv::Mat& frame) const {
  cv::Mat preprocessed = config_.vision.use_kmeans ? RunKMeans(frame) : frame.clone();
  cv::Mat gray;
  cv::cvtColor(preprocessed, gray, cv::COLOR_BGR2GRAY);
  cv::Mat binary;
  cv::threshold(gray, binary, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
  cv::bitwise_not(binary, binary);
  if (config_.vision.erode_kernel_size > 0) {
    const cv::Mat kernel = cv::getStructuringElement(
        cv::MORPH_RECT,
        cv::Size(config_.vision.erode_kernel_size, config_.vision.erode_kernel_size));
    cv::morphologyEx(binary, binary, cv::MORPH_ERODE, kernel);
  }
  return binary;
}

void VisionPipeline::SortTargets(std::map<PieceColor, std::vector<Target>>* targets_by_color) const {
  if (targets_by_color == nullptr) {
    return;
  }
  for (auto& item : *targets_by_color) {
    auto& targets = item.second;
    std::sort(targets.begin(), targets.end(), [](const Target& lhs, const Target& rhs) {
      if (lhs.pick_point.y == rhs.pick_point.y) {
        return lhs.pick_point.x < rhs.pick_point.x;
      }
      return lhs.pick_point.y < rhs.pick_point.y;
    });
  }
}

bool VisionPipeline::PrepareTrayForFrame(
    const cv::Mat& working,
    VisionResult* result,
    calibration::TrayGridResult* tray) const {
  if (result == nullptr || tray == nullptr) {
    return false;
  }
  result->tray_vision_enabled = config_.execution.use_visual_tray;
  if (!config_.execution.use_visual_tray) {
    result->tray_status = "DISABLED";
    return true;
  }

  if (config_.execution.use_manual_tray_corners) {
    // Manual fallback: derive the 10x14 grid from four annotated corner holes
    // instead of running the unstable automatic detector.
    const auto& e = config_.execution;
    std::string error;
    *tray = calibration::BuildTrayGridFromCorners(
        cv::Point2f(static_cast<float>(e.manual_tray_tl[0]),
                    static_cast<float>(e.manual_tray_tl[1])),
        cv::Point2f(static_cast<float>(e.manual_tray_tr[0]),
                    static_cast<float>(e.manual_tray_tr[1])),
        cv::Point2f(static_cast<float>(e.manual_tray_bl[0]),
                    static_cast<float>(e.manual_tray_bl[1])),
        cv::Point2f(static_cast<float>(e.manual_tray_br[0]),
                    static_cast<float>(e.manual_tray_br[1])),
        calibration::TrayGridOptions{}.expected_columns,
        calibration::TrayGridOptions{}.expected_rows, &error);
    if (!tray->ok) {
      result->tray_status = "MANUAL_TRAY_FAILED:" + error;
      result->tray_vision_ok = false;
      return false;
    }
    result->tray_vision_ok = true;
    result->tray_status = tray->status;
    result->tray_candidate_count = tray->candidate_count;
    result->tray_grid_candidate_count = tray->grid_candidate_count;
    result->tray_point_count = static_cast<int>(tray->points.size());
    result->tray_max_grid_residual_px = tray->max_grid_residual_px;
    result->annotated =
        calibration::DrawTrayGridResult(result->annotated, *tray);
    return true;
  }

  *tray = calibration::DetectTrayGrid(working);
  result->tray_vision_ok = tray->ok;
  result->tray_status = tray->status;
  result->tray_candidate_count = tray->candidate_count;
  result->tray_grid_candidate_count = tray->grid_candidate_count;
  result->tray_point_count = static_cast<int>(tray->points.size());
  result->tray_max_grid_residual_px = tray->max_grid_residual_px;
  if (tray->ok) {
    result->annotated = calibration::DrawTrayGridResult(result->annotated, *tray);
  }

  const cv::Scalar color = tray->ok ? cv::Scalar(0, 255, 0)
                                     : cv::Scalar(0, 0, 255);
  std::ostringstream label;
  label << "tray=" << tray->status << " points=" << tray->points.size()
        << "/140 residual=" << std::fixed << std::setprecision(2)
        << tray->max_grid_residual_px << "px";
  cv::putText(result->annotated, label.str(),
              cv::Point(20, std::max(20, result->annotated.rows - 12)),
              cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv::LINE_AA);
  return tray->ok;
}

bool VisionPipeline::BuildCommands(const VisionResult& result,
                                   const calibration::TrayGridResult* tray,
                                   std::vector<RobotCommand>* commands,
                                   PathOptimizationReport* path_report,
                                   bool preserve_placement_order,
                                   std::string* error) const {
  if (commands == nullptr) {
    if (error != nullptr) {
      *error = "commands pointer is null";
    }
    return false;
  }

  commands->clear();
  if (path_report != nullptr) {
    *path_report = PathOptimizationReport();
    path_report->enabled = config_.path_optimization.enabled;
    path_report->mode =
        config_.path_optimization.enabled ? config_.path_optimization.mode : "legacy";
  }

  const auto build_legacy_commands =
      [&](std::vector<RobotCommand>* output) -> bool {
        std::map<PieceColor, std::vector<TargetEntry>> target_pools =
            BuildTargetPools(result.targets_by_color,
                             config_.vision.sort_targets_by_position);
        output->clear();
        output->reserve(result.placements.size());
        cv::Point2d previous_xy = InitialPositionForContinuity(config_);
        double previous_yaw = InitialYaw(config_);
        double cumulative_score = 0.0;
        for (size_t step_index = 0; step_index < result.placements.size();
             ++step_index) {
          const PlacementStep& placement = result.placements[step_index];
          auto target_it = target_pools.find(placement.color);
          if (target_it == target_pools.end() || target_it->second.empty()) {
            if (error != nullptr) {
              *error = "failed to build commands: no available piece for color " +
                       PieceColorToString(placement.color);
            }
            return false;
          }
          TargetEntry target_entry = target_it->second.back();
          target_it->second.pop_back();
          RobotCommand command;
          if (!BuildCommandForPair(config_, tray, placement,
                                   static_cast<int>(step_index),
                                   target_entry, static_cast<int>(step_index),
                                   previous_xy, previous_yaw, &command, error)) {
            return false;
          }
          cumulative_score += command.path_score;
          command.path_cumulative_score = cumulative_score;
          output->push_back(command);
          previous_xy = command.place_mm;
          previous_yaw = command.place_yaw_rad;
        }
        return true;
      };

  std::vector<RobotCommand> legacy_commands;
  if (!build_legacy_commands(&legacy_commands)) {
    return false;
  }
  const PathTotals legacy_totals = SumPathTotals(legacy_commands);
  if (path_report != nullptr) {
    path_report->legacy_translation_mm = legacy_totals.translation_mm;
    path_report->legacy_rotation_rad = legacy_totals.rotation_rad;
    path_report->legacy_score = legacy_totals.score;
  }

  (void)preserve_placement_order;
  std::string mode = config_.path_optimization.mode;
  if (!config_.path_optimization.enabled || mode == "legacy") {
    *commands = legacy_commands;
    if (path_report != nullptr) {
      path_report->enabled = false;
      path_report->mode = "legacy";
      path_report->selected_translation_mm = legacy_totals.translation_mm;
      path_report->selected_rotation_rad = legacy_totals.rotation_rad;
      path_report->selected_score = legacy_totals.score;
    }
    return true;
  }

  if (mode == "assignment_only") {
    std::map<PieceColor, std::vector<TargetEntry>> target_pools =
        BuildTargetPools(result.targets_by_color,
                         config_.vision.sort_targets_by_position);
    commands->reserve(result.placements.size());
    cv::Point2d previous_xy = InitialPositionForContinuity(config_);
    double previous_yaw = InitialYaw(config_);
    double cumulative_score = 0.0;

    for (size_t step_index = 0; step_index < result.placements.size();
         ++step_index) {
      const PlacementStep& placement = result.placements[step_index];
      auto target_it = target_pools.find(placement.color);
      if (target_it == target_pools.end() || target_it->second.empty()) {
        if (error != nullptr) {
          *error = "assignment_only failed: no available piece for color " +
                   PieceColorToString(placement.color);
        }
        return false;
      }

      int best_index = -1;
      RobotCommand best_command;
      double best_score = std::numeric_limits<double>::infinity();
      for (size_t target_index = 0; target_index < target_it->second.size();
           ++target_index) {
        RobotCommand candidate;
        if (!BuildCommandForPair(config_, tray, placement,
                                 static_cast<int>(step_index),
                                 target_it->second[target_index],
                                 static_cast<int>(step_index), previous_xy,
                                 previous_yaw, &candidate, error)) {
          return false;
        }
        if (candidate.path_score < best_score) {
          best_score = candidate.path_score;
          best_index = static_cast<int>(target_index);
          best_command = candidate;
        }
      }

      if (best_index < 0) {
        if (error != nullptr) {
          *error = "assignment_only failed to choose target";
        }
        return false;
      }
      cumulative_score += best_command.path_score;
      best_command.path_cumulative_score = cumulative_score;
      commands->push_back(best_command);
      previous_xy = best_command.place_mm;
      previous_yaw = best_command.place_yaw_rad;
      target_it->second.erase(target_it->second.begin() + best_index);
    }
  } else {
    if (error != nullptr) {
      *error = "invalid path_optimization/mode: " + mode +
               " (expected legacy or assignment_only)";
    }
    return false;
  }

  const PathTotals selected_totals = SumPathTotals(*commands);
  if (path_report != nullptr) {
    path_report->selected_translation_mm = selected_totals.translation_mm;
    path_report->selected_rotation_rad = selected_totals.rotation_rad;
    path_report->selected_score = selected_totals.score;
  }
  return true;
}

double VisionPipeline::NormalizeAngle(double angle_rad) {
  while (angle_rad > CV_PI) {
    angle_rad -= 2.0 * CV_PI;
  }
  while (angle_rad <= -CV_PI) {
    angle_rad += 2.0 * CV_PI;
  }
  return angle_rad;
}

double VisionPipeline::NormalizeAngleModuloPi(double angle_rad) {
  double normalized = NormalizeAngle(angle_rad);
  if (normalized > CV_PI / 2.0) {
    normalized -= CV_PI;
  } else if (normalized < -CV_PI / 2.0) {
    normalized += CV_PI;
  }
  return NormalizeAngle(normalized);
}

double VisionPipeline::NormalizeAngleModuloRightAngle(double angle_rad) {
  const double quarter_turn = CV_PI / 2.0;
  const double normalized = NormalizeAngle(angle_rad);
  const double nearest_equivalent =
      normalized - std::round(normalized / quarter_turn) * quarter_turn;
  return NormalizeAngle(nearest_equivalent);
}

}  // namespace letbe
