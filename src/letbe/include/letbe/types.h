#pragma once

#include <opencv2/core.hpp>

#include <array>
#include <map>
#include <string>
#include <vector>

namespace letbe {

enum class PieceColor {
  YELLOW = 0,
  PURPLE = 1,
  GREEN = 2,
  BLUE = 3,
  ORANGE = 4,
  BROWN = 5,
  RED = 6,
  WHITE = 7,
  UNKNOWN = 8
};

inline std::string PieceColorToString(PieceColor color) {
  switch (color) {
    case PieceColor::YELLOW:
      return "YELLOW";
    case PieceColor::PURPLE:
      return "PURPLE";
    case PieceColor::GREEN:
      return "GREEN";
    case PieceColor::BLUE:
      return "BLUE";
    case PieceColor::ORANGE:
      return "ORANGE";
    case PieceColor::BROWN:
      return "BROWN";
    case PieceColor::RED:
      return "RED";
    case PieceColor::WHITE:
      return "WHITE";
    default:
      return "UNKNOWN";
  }
}

inline bool PieceColorFromIndex(int index, PieceColor* color) {
  if (color == nullptr) {
    return false;
  }
  // t.txt keeps the legacy solver piece order; this maps that order to the
  // physical color names used by logs, config, and tuning.
  switch (index) {
    case 0:
      *color = PieceColor::PURPLE;
      return true;
    case 1:
      *color = PieceColor::YELLOW;
      return true;
    case 2:
      *color = PieceColor::BLUE;
      return true;
    case 3:
      *color = PieceColor::GREEN;
      return true;
    case 4:
      *color = PieceColor::ORANGE;
      return true;
    case 5:
      *color = PieceColor::BROWN;
      return true;
    case 6:
      *color = PieceColor::RED;
      return true;
    case 7:
      *color = PieceColor::WHITE;
      return true;
    default:
      *color = PieceColor::UNKNOWN;
      return false;
  }
}

inline int PieceColorToIndex(PieceColor color) {
  switch (color) {
    case PieceColor::YELLOW:
      return 1;
    case PieceColor::PURPLE:
      return 0;
    case PieceColor::GREEN:
      return 3;
    case PieceColor::BLUE:
      return 2;
    case PieceColor::ORANGE:
      return 4;
    case PieceColor::BROWN:
      return 5;
    case PieceColor::RED:
      return 6;
    case PieceColor::WHITE:
      return 7;
    default:
      return -1;
  }
}

inline const std::vector<PieceColor>& ManagedPieceColors() {
  static const std::vector<PieceColor> kColors = {
      PieceColor::YELLOW, PieceColor::PURPLE, PieceColor::GREEN,
      PieceColor::BLUE,   PieceColor::ORANGE, PieceColor::BROWN,
      PieceColor::RED};
  return kColors;
}

enum class TopFaceFailureCode {
  kNone,
  kNotAttempted,
  kDisabled,
  kInvalidInput,
  kRoiClipped,
  kCandidateTooSmall,
  kHsvPeakTooSmall,
  kHsvMaskEmpty,
  kMultipleComponents,
  kAreaRatioInvalid,
  kShapeRatioInvalid,
  kCenterShiftInvalid,
  kCodeDecodeFailed,
  kCodeMismatch
};

const char* ToCString(TopFaceFailureCode code);

struct TopFaceRefinement {
  bool attempted = false;
  bool success = false;
  TopFaceFailureCode failure_code = TopFaceFailureCode::kNotAttempted;
  std::string failure_detail;
  cv::Rect roi;
  cv::RotatedRect refined_rect;
  cv::Vec3d dominant_hsv{-1.0, -1.0, -1.0};
  int h_radius = 0;
  int s_min = 0;
  int s_max = 0;
  int v_min = 0;
  int v_max = 0;
  int candidate_pixels = 0;
  int eligible_pixels = 0;
  int peak_pixels = 0;
  int final_mask_pixels = 0;
  int largest_component_pixels = 0;
  int second_component_pixels = 0;
  double peak_ratio = 0.0;
  double largest_component_ratio = 0.0;
  double second_component_ratio = 0.0;
  double area_ratio = 0.0;
  double shape_ratio = 0.0;
  double center_shift_px = 0.0;
  double center_shift_short_side_ratio = 0.0;
  double coarse_yaw_rad = 0.0;
  double refined_yaw_rad = 0.0;
  double yaw_shift_rad = 0.0;
  int coarse_raw_status_code = 0;
  int coarse_status_code = 0;
  bool coarse_updown = false;
  int refined_raw_status_code = 0;
  int refined_status_code = 0;
  bool refined_updown = false;
  cv::Mat candidate_mask_roi;
  cv::Mat hsv_mask_roi;
  cv::Mat refined_mask_roi;
};

struct Target {
  cv::RotatedRect rect;
  PieceColor color = PieceColor::UNKNOWN;
  int raw_status_code = 0;
  int status_code = 0;
  bool status_code_repaired = false;
  bool updown = false;
  double yaw = 0.0;
  cv::Point2d legacy_pick_point;
  cv::Point2d stable_pick_point;
  cv::Point2d pick_point;
  bool stable_pick_point_available = false;
  bool stable_pick_point_selected = false;
  TopFaceRefinement top_face;
  bool top_face_refined = false;
  cv::RotatedRect coarse_rect;
  cv::Mat code_mat;
  cv::Mat src_to_code;
  cv::Mat code_to_src;
};

struct PlacementStep {
  int anchor_x = 0;
  int anchor_y = 0;
  double board_x = 0.0;
  double board_y = 0.0;
  double legacy_board_x = 0.0;
  double legacy_board_y = 0.0;
  double center_board_x = 0.0;
  double center_board_y = 0.0;
  bool stable_place_reference_selected = false;
  PieceColor color = PieceColor::UNKNOWN;
  int way = 0;
  int order_index = 0;
};

struct YawPlacementCandidate {
  double relative_place_yaw_rad = 0.0;
  double equivalence_delta_rad = 0.0;
  cv::Point2d place_board;
  cv::Point2d place_mm;
  bool place_reference_adjusted = false;
};

struct RobotCommand {
  int step_index = 0;
  int original_placement_index = 0;
  int target_pool_index = 0;
  PlacementStep placement;
  Target target;
  cv::Point2d pick_mm;
  cv::Point2d raw_place_board;
  cv::Point2d place_board;
  cv::Point2d place_mm;
  double pick_yaw_rad = 0.0;
  double place_yaw_rad = 0.0;
  double raw_place_yaw_rad = 0.0;
  double place_yaw_equivalence_delta_rad = 0.0;
  double previous_yaw_rad = 0.0;
  double yaw_delta_total_rad = 0.0;
  double path_translation_mm = 0.0;
  double path_rotation_rad = 0.0;
  double path_score = 0.0;
  double path_cumulative_score = 0.0;
  double place_compensation_x_mm = 0.0;
  double place_compensation_y_mm = 0.0;
  double place_compensation_yaw_deg = 0.0;
  std::vector<YawPlacementCandidate> yaw_candidates;
  bool place_reference_adjusted = false;
  bool yaw_continuity_selected = false;
  bool place_compensation_applied = false;
  bool unwind_performed_before = false;
  bool use_joint_transfer = false;
  std::array<double, 6> transfer_joints{};
  std::string transfer_mode = "cartesian";
};

struct PathOptimizationReport {
  bool enabled = false;
  std::string mode = "legacy";
  int beam_width = 0;
  int expanded_states = 0;
  double legacy_translation_mm = 0.0;
  double legacy_rotation_rad = 0.0;
  double legacy_score = 0.0;
  double selected_translation_mm = 0.0;
  double selected_rotation_rad = 0.0;
  double selected_score = 0.0;
};

struct VisionGateSummary {
  bool ready = false;
  int expected_targets = 0;
  int total_targets = 0;
  int refinement_attempted = 0;
  int refinement_succeeded = 0;
  int refinement_failed = 0;
  std::string block_reason;
};

struct VisionResult {
  bool execution_ready = false;
  VisionGateSummary gate;
  bool tray_vision_enabled = false;
  bool tray_vision_ok = false;
  std::string tray_status = "DISABLED";
  int tray_candidate_count = 0;
  int tray_grid_candidate_count = 0;
  int tray_point_count = 0;
  double tray_max_grid_residual_px = 0.0;
  std::map<PieceColor, std::vector<Target>> targets_by_color;
  int total_targets = 0;
  cv::Mat raw_image;
  cv::Mat working_image;
  cv::Mat preprocessed_image;
  cv::Mat gray_image;
  cv::Mat otsu_mask;
  cv::Mat inverted_mask;
  cv::Mat binary_mask;
  cv::Mat top_face_mask;
  cv::Mat annotated;
  std::vector<PlacementStep> placements;
  std::vector<RobotCommand> commands;
  PathOptimizationReport path_optimization;
};

}  // namespace letbe
