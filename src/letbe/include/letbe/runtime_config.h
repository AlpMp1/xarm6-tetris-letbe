#pragma once

#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <ros/ros.h>

#include "letbe/types.h"

namespace letbe {

// 4096 px covers expansion across a full 4K image while preventing an
// operator-supplied integer from overflowing OpenCV's int-based Rect geometry.
inline constexpr int kMaxTopFaceRoiExpandPx = 4096;

// CameraConfig deliberately keeps a small set of fields that are useful in day-to-day
// operation. The camera itself is still started by the Orbbec ROS wrapper, but keeping
// the model / namespace / serial / topic in our own config makes the whole project
// self-describing and much easier to hand over or revisit later.
struct CameraConfig {
  std::string model = "gemini335";
  std::string ros_namespace = "/camera";
  std::string serial_number;
  std::string color_image_topic = "/camera/color/image_rect_color";
  int color_width = 1280;
  int color_height = 720;
  int color_fps = 30;
  double color_exposure = 15.0;
  double color_gain = 15.0;
};

// RobotConfig is intentionally simple in the first version. In a ROS deployment the
// robot IP is usually consumed by the xArm driver launch file, not by this package
// directly. We still keep the IP here because the operator almost always wants a single
// config file that explains "which robot this project expects to talk to".
struct RobotConfig {
  std::string model = "xarm";
  std::string ip_address;
  std::string ros_namespace = "/xarm";
  double connect_timeout_sec = 15.0;
  double state_freshness_sec = 1.0;
};

enum class PlanarTransformType {
  kAffine,
  kHomography,
};

enum class HeightModelType {
  kPlane,
  kQuadratic,
};

enum class ReferencePointMode {
  kLegacy,
  kStable,
};

// PlanarTransform2D is the heart of the calibration layer.
//
// Why keep this as a typed object instead of a naked number array?
// 1. The config becomes self-explanatory: the operator can see whether the current
//    transform is affine or homography.
// 2. The runtime can reject invalid configurations earlier.
// 3. The bd tools can emit YAML snippets that map directly onto this structure.
//
// Coefficient layout:
// - affine:     [a, b, c, d, e, f] stored in coefficients[0..5]
//               x' = a*x + b*y + c
//               y' = d*x + e*y + f
// - homography: [h00, h01, h02, h10, h11, h12, h20, h21, h22]
//               x' = (h00*x + h01*y + h02) / (h20*x + h21*y + h22)
//               y' = (h10*x + h11*y + h12) / (h20*x + h21*y + h22)
struct PlanarTransform2D {
  PlanarTransformType type = PlanarTransformType::kAffine;
  std::array<double, 9> coefficients{
      1.0, 0.0, 0.0,
      0.0, 1.0, 0.0,
      0.0, 0.0, 1.0};

  cv::Point2d Apply(double x, double y) const {
    if (type == PlanarTransformType::kAffine) {
      return cv::Point2d(coefficients[0] * x + coefficients[1] * y + coefficients[2],
                         coefficients[3] * x + coefficients[4] * y + coefficients[5]);
    }

    const double denominator = coefficients[6] * x + coefficients[7] * y + coefficients[8];
    if (std::abs(denominator) < 1e-12) {
      return cv::Point2d(std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::quiet_NaN());
    }
    return cv::Point2d(
        (coefficients[0] * x + coefficients[1] * y + coefficients[2]) / denominator,
        (coefficients[3] * x + coefficients[4] * y + coefficients[5]) / denominator);
  }
};

// HeightModel2D maps robot-space XY to final TCP Z.
//
// plane:     z = a*x + b*y + c
// quadratic: z = a*x*x + b*y*y + c*x*y + d*x + e*y + f
struct HeightModel2D {
  HeightModelType type = HeightModelType::kPlane;
  std::array<double, 6> coefficients{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  double Evaluate(double x, double y) const {
    if (type == HeightModelType::kQuadratic) {
      return coefficients[0] * x * x + coefficients[1] * y * y +
             coefficients[2] * x * y + coefficients[3] * x +
             coefficients[4] * y + coefficients[5];
    }
    return coefficients[0] * x + coefficients[1] * y + coefficients[2];
  }
};

struct TopFaceRefineConfig {
  bool enabled = true;
  bool required = true;
  int roi_expand_px = 10;
  int highlight_v_max = 230;
  int hist_h_bins = 30;
  int hist_s_bins = 32;
  int default_h_radius = 20;
  int default_s_radius = 20;
  int v_lower_radius = 20;
  int v_upper_radius = 10;
  int red_h_radius = 12;
  int red_s_radius = 12;
  int close_kernel = 5;
  int open_kernel = 3;
  int min_candidate_pixels = 500;
  int min_peak_pixels = 100;
  double min_peak_ratio = 0.05;
  double min_largest_component_ratio = 0.80;
  double max_second_component_ratio = 0.15;
  double max_center_shift_short_side_ratio = 0.35;
  double square_area_ratio_min = 0.35;
  double square_area_ratio_max = 1.05;
  double coded_area_ratio_min = 0.35;
  double coded_area_ratio_max = 1.05;
  double coded_shape_ratio_min = 1.20;
  double coded_shape_ratio_max = 1.80;
  double line_area_ratio_min = 0.45;
  double line_area_ratio_max = 1.05;
};

bool ValidateTopFaceRefineConfig(const TopFaceRefineConfig& config,
                                 std::string* error);

struct VisionConfig {
  TopFaceRefineConfig top_face_refine;
  bool mirror_image = false;
  bool use_kmeans = true;
  int kmeans_clusters = 3;
  int kmeans_attempts = 3;
  int erode_kernel_size = 2;
  double contour_min_area = 5000.0;
  double contour_max_area = 12000.0;
  double square_ratio_min = 0.7;
  double square_ratio_max = 1.3;
  double coded_ratio_min = 1.2;
  double coded_ratio_max = 1.8;
  double line_ratio_min = 3.5;
  double line_ratio_max = 6.0;
  int code_sample_margin_px = 30;
  double code_sample_min_on_ratio = 0.45;
  bool code_decode_repair_enabled = true;
  int code_decode_max_hamming_distance = 1;

  int expected_total_targets = 35;
  bool sort_targets_by_position = true;
  bool save_debug_images = true;
  std::string debug_output_dir = "/home/lhy/xarm_ws/src/letbe/vision_report_images";
};

struct StrategyConfig {
  std::string template_path;
  int expected_commands = 34;
  ReferencePointMode reference_point_mode = ReferencePointMode::kLegacy;
  bool stable_orange_enabled = true;
  bool stable_red_enabled = true;
  bool stable_yellow_enabled = true;
  bool stable_purple_enabled = true;
  bool stable_green_enabled = true;
  bool stable_blue_enabled = true;
  bool stable_brown_enabled = true;

  // Canonical image-space points in the normalized code image. These are the
  // former hardcoded "experience values" used before mapping pixels to robot XY.
  std::array<double, 2> legacy_pick_purple_updown_true{247.0, 53.0};
  std::array<double, 2> legacy_pick_purple_updown_false{53.0, 147.0};
  std::array<double, 2> legacy_pick_yellow_updown_true{52.0, 52.0};
  std::array<double, 2> legacy_pick_yellow_updown_false{249.0, 149.0};
  std::array<double, 2> legacy_pick_blue{148.0, 52.0};
  std::array<double, 2> legacy_pick_green{150.0, 50.0};
  std::array<double, 2> legacy_pick_orange{50.0, 50.0};
  std::array<double, 2> legacy_pick_brown_updown_true{150.0, 50.0};
  std::array<double, 2> legacy_pick_brown_updown_false{150.0, 150.0};
  std::array<double, 2> legacy_pick_red{150.0, 50.0};

  // Stable-mode points. For L pieces, stable mode computes the long-edge middle
  // cell and then applies this optional canonical offset. GREEN/BLUE Z/S and
  // BROWN T pieces use the normalized 300x200 whole-piece center directly.
  std::array<double, 2> stable_pick_orange{100.0, 100.0};
  std::array<double, 2> stable_pick_red{200.0, 50.0};
  std::array<double, 2> stable_pick_yellow_offset{0.0, 0.0};
  std::array<double, 2> stable_pick_purple_offset{0.0, 0.0};

  // Required task strategy:
  // - support_first: old behavior, return the first legacy DFS plan.
  // - precomputed_color_diversity: load the fixed offline plan and verify it.
  std::string required_mode = "support_first";
  std::string required_precomputed_plan_path;
  int required_min_colors_per_row = 4;
  bool required_verify_precomputed_plan = true;
  bool required_fallback_to_support_first = true;

  // Advanced task strategy:
  // - support_first: old behavior, return the first support-valid plan.
  // - row_fullness: search support-valid plans and prefer maximum full rows.
  std::string advanced_mode = "row_fullness";
  int advanced_beam_width = 300;
  int advanced_max_expand_per_state = 80;
  int advanced_max_search_nodes = 2000000;
  double advanced_max_search_time_sec = 3.0;
  bool advanced_fallback_to_support_first = true;
};

struct YawContinuityConfig {
  bool enabled = false;
  std::string pick_yaw_mode = "hold_previous";
  bool place_yaw_equivalence_enabled = true;
  double square_equivalence_deg = 90.0;
  double line_equivalence_deg = 180.0;
  double l_equivalence_deg = 0.0;
  double coded_equivalence_deg = 0.0;
  double green_equivalence_deg = 180.0;
  double blue_equivalence_deg = 180.0;
  double brown_equivalence_deg = 0.0;
  double interpolation_min_total_distance_mm = 30.0;
  bool j6_guard_enabled = true;
  bool j6_feedback_required = true;
  double j6_feedback_max_age_sec = 1.0;
  double j6_reset_threshold_rad = 4.2;
  double j6_abort_threshold_rad = 5.8;
  double j6_neutral_pick_yaw_rad = 0.0;
  bool log_each_command = true;
};

// J6 safety is independent from TCP yaw continuity. All values are expressed
// in degrees at this configuration boundary and converted only where a robot
// API explicitly requires radians.
struct J6ControlConfig {
  bool safety_enabled = true;
  bool auto_unwind_enabled = true;
  bool continuity_enabled = true;
  bool formal_run_requires_safety = true;
  double center_deg = 0.0;
  double planning_limit_deg = 150.0;
  double hard_limit_deg = 180.0;
  double prediction_margin_deg = 20.0;
  double unwind_target_deg = 0.0;
  double unwind_speed_deg_s = 60.0;
  double unwind_acc_deg_s2 = 180.0;
  double unwind_tolerance_deg = 3.0;
  double unwind_timeout_sec = 8.0;
  double feedback_timeout_sec = 1.0;
  double cartesian_sample_translation_mm = 20.0;
  double cartesian_sample_rotation_deg = 5.0;
};

struct TransferMotionConfig {
  bool enabled = false;
  std::string mode = "cartesian";
  bool preflight_enabled = true;
  bool fallback_before_pick = true;
  double joint_speed_deg_s = 60.0;
  double joint_acc_deg_s2 = 180.0;
  double joint_tolerance_deg = 2.0;
  double timeout_sec = 12.0;
  double max_joint_jump_deg = 120.0;
};

struct PathOptimizationConfig {
  bool enabled = false;
  std::string mode = "assignment_only";
  double translation_weight = 0.25;
  double rotation_weight = 0.75;
  double translation_norm_mm = 300.0;
  double rotation_norm_rad = 1.5708;
  int beam_width = 30;
  int max_expand_per_state = 80;
  bool log_summary = true;
  bool log_each_step = false;
};

// CalibrationConfig groups all geometry-related mappings in one place.
// The intent is to make "where does this point come from?" obvious:
// - pick_transform: pixel(u,v) -> robot pick plane (x,y)
// - place_transform: board local (x,y) -> robot place plane (x,y)
// - z models are still kept under move_service because they are applied during motion
//   execution, but the plan is now clear enough to evolve cleanly.
struct CalibrationConfig {
  PlanarTransform2D pick_transform{
      PlanarTransformType::kAffine,
      {-0.5074362024613708, 0.003388074569579236, 515.6261601803585,
       0.0003950750402055281, 0.5083150803913823, -639.3093078957887,
       0.0, 0.0, 1.0}};
  PlanarTransform2D place_transform{
      PlanarTransformType::kAffine,
      {-19.98166406626286, 0.0005595194328336106, 603.5940051948121,
       0.1516308618942013, -20.16097342615276, 83.92940172742787,
       0.0, 0.0, 1.0}};
};

struct ExecutionConfig {
  bool dry_run = true;
  bool use_visual_tray = false;
  bool execute_once = true;
  std::string task_entry_mode = "required";
  int advanced_expected_total = 0;
  std::vector<std::string> advanced_color_order;
  std::string move_service_name = "/letbe/move_once";
  bool prepare_xarm_before_go_home = true;
  bool go_home_before_vision = true;
  bool go_home_after_analysis = false;
  bool go_home_after_finish = false;
  bool wait_for_vision_window_confirm = true;
  std::string vision_confirm_window_name = "letbe_execution_confirm";
  bool prepare_arm_before_vision = true;
  bool prepare_arm_before_execute = false;
  std::string prepare_move_service_name = "/xarm/move_line";
  double prepare_mvacc = 1000.0;
  double prepare_mvvelo = 300.0;
  double prepare_mvtime = 0.0;
  double prepare_mvradii = 20.0;
  std::vector<float> standby_pose = {330.0f, 0.0f, 485.0f, 3.14f, 0.0f, 0.0f};
  bool timing_report_enabled = false;
  std::string timing_report_output_dir =
      "/home/lhy/xarm_ws/src/letbe/speed_report/assets";
  std::string timing_report_label = "run";
  double yellow_pick_x_offset_mm = 0.0;
  double purple_pick_x_offset_mm = 0.0;
  double green_pick_x_offset_mm = 0.0;
  double blue_pick_x_offset_mm = 0.0;
  double orange_pick_x_offset_mm = 0.0;
  double brown_pick_x_offset_mm = 0.0;
  double red_pick_x_offset_mm = 0.0;
};

struct StepPlaceCompensation {
  double x_mm = 0.0;
  double y_mm = 0.0;
  double yaw_deg = 0.0;
};

double PickXOffsetMmForColor(const ExecutionConfig& config, PieceColor color);

struct MotionPathProfile {
  double pick_approach_mvradii = 0.0;
  double pick_descend_mvradii = 0.0;
  double pick_lift_mvradii = 0.0;
  double place_approach_mvradii = 0.0;
  double place_descend_mvradii = 0.0;
  double place_lift_mvradii = 20.0;
  bool wait_at_pick_approach = true;
  bool wait_at_pick_lift = true;
  bool wait_at_place_approach = true;
  bool wait_at_place_lift = false;
};

struct MoveServiceConfig {
  std::string pose_topic = "/xarm/xarm_states";
  std::string move_line_service = "/xarm/move_line";
  std::string move_lineb_service = "/xarm/move_lineb";
  std::string go_home_service = "/xarm/go_home";
  std::string clear_err_service = "/xarm/clear_err";
  std::string motion_ctrl_service = "/xarm/motion_ctrl";
  std::string set_mode_service = "/xarm/set_mode";
  std::string set_state_service = "/xarm/set_state";
  std::string move_once_service = "/letbe/move_once";
  std::string suction_service = "/xarm/set_controller_dout";
  std::string sleep_topic = "/xarm/sleep_sec";
  std::string wait_for_finish_param = "/xarm/wait_for_finish";
  int suction_io_num = 1;
  bool suction_enabled = true;
  double wait_position_tolerance_mm = 1.0;
  double wait_timeout_sec = 20.0;
  double up_height_mm = 130.0;
  double approach_height_delta_mm = 20.0;
  double pick_roll_rad = 3.14;
  double pick_pitch_rad = 0.0;
  double pick_yaw_rad = 0.0;
  double place_roll_rad = 3.14;
  double place_pitch_rad = 0.0;
  bool place_yaw_pi_guard_enabled = true;
  double place_yaw_pi_guard_threshold_rad = 0.02;
  double place_yaw_pi_guard_replacement_rad = -3.13;
  std::string motion_profile = "debug";
  double motion_queue_sleep_sec = 0.2;
  MotionPathProfile debug_profile{};
  MotionPathProfile continuous_profile{20.0, 20.0, 20.0, 20.0, 20.0, 20.0,
                                       false, false, false, false};
  double pick_reach_warn_radius_mm = 560.0;
  double pick_reach_hard_limit_radius_mm = 590.0;
  HeightModel2D pick_z_model{
      HeightModelType::kPlane,
      {0.021268, -0.002919, 70.8829, 0.0, 0.0, 0.0}};
  HeightModel2D place_z_model{
      HeightModelType::kPlane,
      {0.0169124375, 0.0124341232, 82.8502605, 0.0, 0.0, 0.0}};
  bool place_release_above_enabled = false;
  double place_release_above_delta_mm = 0.0;
  double place_release_above_dwell_sec = 0.0;
  double suction_on_delay_sec = 0.3;
  double suction_settle_sec = 0.5;
  double suction_off_delay_sec = 0.3;
  double release_settle_sec = 0.5;
  bool go_home_on_start = false;
  double go_home_mvvelo = 0.35087719298;
  double go_home_mvacc = 1000.0;
  double go_home_mvtime = 0.0;
  double move_mvacc = 500.0;
  double move_mvvelo = 200.0;
  double move_mvtime = 0.0;
  double move_mvradii = 20.0;
};

struct AppConfig {
  CameraConfig camera;
  RobotConfig robot;
  VisionConfig vision;
  StrategyConfig strategy;
  YawContinuityConfig yaw_continuity;
  J6ControlConfig j6_control;
  TransferMotionConfig transfer_motion;
  PathOptimizationConfig path_optimization;
  CalibrationConfig calibration;
  ExecutionConfig execution;
  std::vector<StepPlaceCompensation> required_step_place_compensation;
  MoveServiceConfig move_service;
};

// Validates the numeric fields exposed by the runtime configuration UI. LoadConfig
// calls this after every parameter has been read, so the same contract applies to
// startup YAML and to the UI's isolated pre-write candidate configuration.
bool ValidateRuntimeConfig(const AppConfig& config, std::string* error);
bool LoadConfig(ros::NodeHandle& private_nh, AppConfig* config, std::string* error);
std::string DescribeConfig(const AppConfig& config);
const char* ToCString(PlanarTransformType type);
const char* ToCString(HeightModelType type);
const char* ToCString(ReferencePointMode mode);
cv::Point2d ApplyPlanarTransform(const PlanarTransform2D& transform, double x, double y);
double EvaluateHeightModel(const HeightModel2D& model, double x, double y);
bool IsFinitePoint(const cv::Point2d& point);

}  // namespace letbe
