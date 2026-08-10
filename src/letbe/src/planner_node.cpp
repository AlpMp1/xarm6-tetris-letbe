#include <cmath>
#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <exception>
#include <fstream>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <ros/ros.h>
#include <sensor_msgs/image_encodings.h>
#include <std_srvs/Trigger.h>
#include <xarm_msgs/ClearErr.h>
#include <xarm_msgs/CheckCartesianPath.h>
#include <xarm_msgs/CheckMotionPath.h>
#include <xarm_msgs/CheckJointPath.h>
#include <xarm_msgs/Move.h>
#include <xarm_msgs/RobotMsg.h>
#include <xarm_msgs/SetAxis.h>
#include <xarm_msgs/SetInt16.h>
#include <xarm_msgs/SolveFK.h>
#include <xarm_msgs/SolveIK.h>

#include "letbe/ExecutionStatus.h"
#include "letbe/Move_once.h"
#include "letbe/adaptive_j6_path.h"
#include "letbe/controller_motion_plan.h"
#include "letbe/execution_approval_gate.h"
#include "letbe/j6_run_search.h"
#include "letbe/j6_safety_planner.h"
#include "letbe/pick_place_waypoints.h"
#include "letbe/preflight_metrics.h"
#include "letbe/preflight_attempt_latch.h"
#include "letbe/runtime_config.h"
#include "letbe/vision_pipeline.h"
#include "letbe/wrist_branch_continuity.h"
#include "letbe/xarm_planning_client.h"
#include "letbe/yaw_candidates.h"
#include "letbe/yaw_run_search.h"

namespace letbe {
namespace {

enum class PlannerStage {
  kRequiredWaitVision,
  kAdvancedWaitVision,
  kDone,
};

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
constexpr std::size_t kMaxIkBranchAttempts = 10;
constexpr std::size_t kJ6RunBeamWidth = 8;
constexpr std::size_t kJ6RunFinalistCount = 8;

double SecondsSince(const ros::WallTime& start) {
  return (ros::WallTime::now() - start).toSec();
}

std::string FormatSeconds(double seconds) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << seconds << "s";
  return oss.str();
}

double DegreesToRadians(double degrees) {
  constexpr double kPi = 3.14159265358979323846;
  return degrees * kPi / 180.0;
}

std::string Stamp() {
  std::ostringstream oss;
  oss << ros::Time::now().toNSec();
  return oss.str();
}

std::string RobotServiceName(const std::string& robot_namespace,
                             const std::string& service) {
  std::string base = robot_namespace.empty() ? "/xarm" : robot_namespace;
  if (base.front() != '/') {
    base.insert(base.begin(), '/');
  }
  while (base.size() > 1 && base.back() == '/') {
    base.pop_back();
  }
  return base + "/" + service;
}

std::string SanitizeFileToken(std::string token) {
  for (char& ch : token) {
    const bool safe = std::isalnum(static_cast<unsigned char>(ch)) ||
                      ch == '_' || ch == '-';
    if (!safe) {
      ch = '_';
    }
  }
  return token.empty() ? "run" : token;
}

int DisplayStepIndex(int zero_based_step_index) {
  return zero_based_step_index + 1;
}

std::string BuildCommandSummary(const std::vector<RobotCommand>& commands,
                                bool include_path_cost) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2);
  for (const auto& command : commands) {
    oss << "step=" << DisplayStepIndex(command.step_index) << " color="
        << PieceColorToString(command.placement.color) << " board=("
        << command.place_board.x << "," << command.place_board.y << ")"
        << " pick_ref="
        << (command.target.stable_pick_point_selected ? "stable" : "legacy")
        << " place_ref="
        << (command.placement.stable_place_reference_selected ? "stable" : "legacy")
        << " pick_mm=(" << command.pick_mm.x << "," << command.pick_mm.y << ")"
        << " place_mm=(" << command.place_mm.x << "," << command.place_mm.y << ")"
        << " pick_yaw=" << command.pick_yaw_rad
        << " place_yaw=" << command.place_yaw_rad
        << " yaw_eq_delta=" << command.place_yaw_equivalence_delta_rad
        << " yaw_delta=" << command.yaw_delta_total_rad
        << " place_ref_adjusted="
        << (command.place_reference_adjusted ? "true" : "false")
        << " place_comp=(" << command.place_compensation_x_mm << ","
        << command.place_compensation_y_mm << ","
        << command.place_compensation_yaw_deg << "deg)"
        << " yaw_mode="
        << (command.yaw_continuity_selected ? "continuous" : "legacy");
    if (include_path_cost) {
      oss << " original_step=" << DisplayStepIndex(command.original_placement_index)
          << " target_rank=" << command.target_pool_index
          << " raw_board=(" << command.raw_place_board.x << ","
          << command.raw_place_board.y << ")"
          << " path_trans=" << command.path_translation_mm
          << " path_rot=" << command.path_rotation_rad
          << " path_score=" << command.path_score
          << " path_score_sum=" << command.path_cumulative_score;
    }
    oss << "\n";
  }
  return oss.str();
}

double PercentChange(double baseline, double selected) {
  if (std::abs(baseline) < 1e-9) {
    return 0.0;
  }
  return (selected - baseline) * 100.0 / baseline;
}

std::string BuildPathOptimizationSummary(const PathOptimizationReport& report) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2);
  oss << "path optimization: mode=" << report.mode
      << ", enabled=" << (report.enabled ? "true" : "false")
      << ", beam_width=" << report.beam_width
      << ", expanded_states=" << report.expanded_states
      << ", legacy={translation=" << report.legacy_translation_mm
      << "mm, rotation=" << report.legacy_rotation_rad
      << "rad, score=" << report.legacy_score << "}"
      << ", selected={translation=" << report.selected_translation_mm
      << "mm, rotation=" << report.selected_rotation_rad
      << "rad, score=" << report.selected_score << "}"
      << ", improvement={translation="
      << PercentChange(report.legacy_translation_mm,
                       report.selected_translation_mm)
      << "%, rotation="
      << PercentChange(report.legacy_rotation_rad,
                       report.selected_rotation_rad)
      << "%, score="
      << PercentChange(report.legacy_score, report.selected_score) << "%}";
  return oss.str();
}

std::string Trim(const std::string& input) {
  const auto first = input.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = input.find_last_not_of(" \t\r\n");
  return input.substr(first, last - first + 1);
}

std::string NormalizeToken(std::string token) {
  token = Trim(token);
  std::transform(token.begin(), token.end(), token.begin(),
                 [](unsigned char ch) {
                   if (ch == '-' || ch == '_' || ch == '/' || ch == ',') {
                     return ' ';
                   }
                   return static_cast<char>(std::toupper(ch));
                 });
  return Trim(token);
}

std::vector<std::string> SplitOrderTokens(std::string input) {
  for (char& ch : input) {
    if (ch == ',' || ch == ';' || ch == '>' || ch == '-' || ch == '/' ||
        ch == '|') {
      ch = ' ';
    }
  }
  std::istringstream iss(input);
  std::vector<std::string> tokens;
  std::string token;
  while (iss >> token) {
    tokens.push_back(token);
  }
  return tokens;
}

bool ParseColorToken(const std::string& token, PieceColor* color) {
  if (color == nullptr) {
    return false;
  }
  const std::string normalized = NormalizeToken(token);
  if (normalized == "Y" || normalized == "YELLOW" || token == "黄" ||
      token == "黄色") {
    *color = PieceColor::YELLOW;
    return true;
  }
  if (normalized == "P" || normalized == "PURPLE" || token == "紫" ||
      token == "紫色") {
    *color = PieceColor::PURPLE;
    return true;
  }
  if (normalized == "G" || normalized == "GREEN" || token == "绿" ||
      token == "绿色") {
    *color = PieceColor::GREEN;
    return true;
  }
  if (normalized == "BL" || normalized == "BLUE" || token == "蓝" ||
      token == "蓝色") {
    *color = PieceColor::BLUE;
    return true;
  }
  if (normalized == "O" || normalized == "ORANGE" || token == "橙" ||
      token == "橙色") {
    *color = PieceColor::ORANGE;
    return true;
  }
  if (normalized == "BR" || normalized == "BROWN" || token == "棕" ||
      token == "棕色") {
    *color = PieceColor::BROWN;
    return true;
  }
  if (normalized == "R" || normalized == "RED" || token == "红" ||
      token == "红色") {
    *color = PieceColor::RED;
    return true;
  }
  return false;
}

std::string FormatColorOrder(const std::vector<PieceColor>& order) {
  std::ostringstream oss;
  for (size_t i = 0; i < order.size(); ++i) {
    if (i > 0) {
      oss << " -> ";
    }
    oss << PieceColorToString(order[i]);
  }
  return oss.str();
}

bool ReadOperatorLine(const std::string& prompt, std::string* line) {
  if (line == nullptr) {
    return false;
  }
  std::cout << prompt << std::flush;
  std::ifstream tty("/dev/tty");
  if (tty.is_open()) {
    return static_cast<bool>(std::getline(tty, *line));
  }
  return static_cast<bool>(std::getline(std::cin, *line));
}

}  // namespace

class PlannerNode {
 public:
  PlannerNode() : nh_(), pnh_("~"), image_transport_(nh_) {}

  bool Init() {
    std::string error;
    if (!LoadConfig(pnh_, &config_, &error)) {
      ROS_ERROR_STREAM("failed to load config: " << error);
      return false;
    }
    ROS_INFO_STREAM("planner_node config: " << DescribeConfig(config_));
    ROS_WARN_STREAM("placement coordinate source: "
                    << (config_.execution.use_visual_tray
                            ? "visual tray (strict, no static fallback)"
                            : "static place_transform"));
    vision_window_confirmed_ = !config_.execution.wait_for_vision_window_confirm;
    if (config_.execution.wait_for_vision_window_confirm) {
      ROS_INFO_STREAM("vision confirmation window enabled: close window '"
                      << config_.execution.vision_confirm_window_name
                      << "' to start execution");
    }

    pipeline_ = std::make_unique<VisionPipeline>(config_);
    if (!pipeline_->Initialize(&error)) {
      ROS_ERROR_STREAM("failed to initialize vision pipeline: " << error);
      return false;
    }

    planning_status_pub_ =
        nh_.advertise<letbe::ExecutionStatus>("/letbe/planning_status", 10,
                                              true);
    authorize_execution_server_ = nh_.advertiseService(
        "/letbe/authorize_execution",
        &PlannerNode::AuthorizeExecution, this);
    state_sub_ = nh_.subscribe(config_.move_service.pose_topic, 20,
                               &PlannerNode::StateCallback, this);

    if (!config_.execution.dry_run) {
      move_once_client_ = nh_.serviceClient<letbe::Move_once>(
          config_.execution.move_service_name);
      go_home_client_ =
          nh_.serviceClient<xarm_msgs::Move>(config_.move_service.go_home_service);
      clear_err_client_ = nh_.serviceClient<xarm_msgs::ClearErr>(
          config_.move_service.clear_err_service);
      motion_ctrl_client_ = nh_.serviceClient<xarm_msgs::SetAxis>(
          config_.move_service.motion_ctrl_service);
      set_mode_client_ = nh_.serviceClient<xarm_msgs::SetInt16>(
          config_.move_service.set_mode_service);
      set_state_client_ = nh_.serviceClient<xarm_msgs::SetInt16>(
          config_.move_service.set_state_service);
      solve_ik_client_ = nh_.serviceClient<xarm_msgs::SolveIK>(
          RobotServiceName(config_.robot.ros_namespace, "solve_ik"));
      solve_fk_client_ = nh_.serviceClient<xarm_msgs::SolveFK>(
          RobotServiceName(config_.robot.ros_namespace, "solve_fk"));
      check_cartesian_path_client_ =
          nh_.serviceClient<xarm_msgs::CheckCartesianPath>(
              RobotServiceName(config_.robot.ros_namespace,
                               "check_cartesian_path"));
      check_motion_path_client_ = nh_.serviceClient<xarm_msgs::CheckMotionPath>(
          RobotServiceName(config_.robot.ros_namespace,
                           "check_motion_path"));
      check_joint_path_client_ = nh_.serviceClient<xarm_msgs::CheckJointPath>(
          RobotServiceName(config_.robot.ros_namespace, "check_joint_path"));
      move_joint_client_ = nh_.serviceClient<xarm_msgs::Move>(
          RobotServiceName(config_.robot.ros_namespace, "move_joint"));

      XarmPlanningCalls planning_calls;
      planning_calls.solve_ik = [this](xarm_msgs::SolveIK* service) {
        return service != nullptr && solve_ik_client_.call(*service);
      };
      planning_calls.solve_fk = [this](xarm_msgs::SolveFK* service) {
        return service != nullptr && solve_fk_client_.call(*service);
      };
      planning_calls.check_cartesian_path =
          [this](xarm_msgs::CheckCartesianPath* service) {
            return service != nullptr &&
                   check_cartesian_path_client_.call(*service);
          };
      planning_calls.check_motion_path =
          [this](xarm_msgs::CheckMotionPath* service) {
            return service != nullptr &&
                   check_motion_path_client_.call(*service);
          };
      planning_calls.check_joint_path =
          [this](xarm_msgs::CheckJointPath* service) {
            return service != nullptr && check_joint_path_client_.call(*service);
          };
      planning_calls.move_joint = [this](xarm_msgs::Move* service) {
        nh_.setParam(config_.move_service.wait_for_finish_param, false);
        return service != nullptr && move_joint_client_.call(*service);
      };
      planning_calls.read_state = [this] { return ReadState(); };
      planning_calls.now_sec = [] { return ros::WallTime::now().toSec(); };
      planning_calls.sleep_sec = [](double seconds) {
        ros::WallDuration(seconds).sleep();
      };
      XarmPlanningOptions planning_options;
      planning_options.feedback_timeout_sec =
          config_.j6_control.feedback_timeout_sec;
      planning_options.j6_center_rad =
          DegreesToRadians(config_.j6_control.center_deg);
      planning_options.hard_j6_limit_rad =
          DegreesToRadians(config_.j6_control.hard_limit_deg);
      planning_options.joint_tolerance_rad =
          DegreesToRadians(config_.j6_control.unwind_tolerance_deg);
      planning_client_ = std::make_unique<XarmPlanningClient>(
          std::move(planning_calls), planning_options);
      if (config_.execution.prepare_arm_before_vision ||
          config_.execution.prepare_arm_before_execute) {
        prepare_move_client_ =
            nh_.serviceClient<xarm_msgs::Move>(config_.execution.prepare_move_service_name);
      }
    }

    if (config_.execution.task_entry_mode == "advanced") {
      stage_ = PlannerStage::kAdvancedWaitVision;
      if (!ConfigureAdvancedTaskFromConfig() && !ConfigureAdvancedTask()) {
        ROS_WARN("advanced task setup cancelled");
        return false;
      }
      ResetVisionConfirmation();
      if (!PrepareAdvancedVisionPose()) {
        return false;
      }
      ROS_WARN("advanced entry mode armed; wait for the confirmation window, then close it or press SPACE/ENTER/q to execute");
    } else {
      stage_ = PlannerStage::kRequiredWaitVision;
      if (!config_.execution.dry_run && config_.execution.go_home_before_vision) {
        if (!PrepareXArmForMotion("before vision go_home") ||
            !CallGoHome("before vision")) {
          return false;
        }
      }
      if (!config_.execution.dry_run &&
          config_.execution.prepare_arm_before_vision &&
          !PrepareArm("before vision")) {
        return false;
      }
    }

    annotated_pub_ = image_transport_.advertise("/letbe/vision/annotated", 1);
    image_sub_ = image_transport_.subscribe(
        config_.camera.color_image_topic, 1, &PlannerNode::ImageCallback, this);
    return true;
  }

 private:
  bool AuthorizeExecution(std_srvs::Trigger::Request&,
                          std_srvs::Trigger::Response& response) {
    std::lock_guard<std::mutex> wait_lock(approval_wait_mutex_);
    const ExecutionAuthorizationResult result =
        execution_approval_gate_.TryAuthorize();
    response.success = result.accepted;
    response.message = result.message;
    if (!result.accepted) {
      return true;
    }

    PublishPreflightStatus("execution_authorized", 0,
                           "已收到开始执行授权，正在复核机械臂状态");
    approval_cv_.notify_all();
    return true;
  }

  void StateCallback(const xarm_msgs::RobotMsg::ConstPtr& msg) {
    if (msg->pose.size() < 6 || msg->angle.size() < 6) {
      return;
    }
    RobotStateSnapshot snapshot;
    snapshot.available = true;
    for (std::size_t index = 0; index < 6; ++index) {
      snapshot.pose[index] = msg->pose[index];
      snapshot.joints[index] = msg->angle[index];
    }
    snapshot.state = msg->state;
    snapshot.error = msg->err;
    snapshot.received_at_sec = ros::WallTime::now().toSec();
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_ = snapshot;
  }

  RobotStateSnapshot ReadState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return state_;
  }

  bool ValidatePlanningState(const RobotStateSnapshot& state,
                             std::string* error) const {
    const double now_sec = ros::WallTime::now().toSec();
    if (!state.available) {
      *error = "robot feedback is unavailable";
      return false;
    }
    if (!std::isfinite(state.received_at_sec) ||
        now_sec - state.received_at_sec >
            config_.j6_control.feedback_timeout_sec) {
      *error = "robot feedback is stale";
      return false;
    }
    if (state.error != 0) {
      *error = "robot reports controller error " +
               std::to_string(state.error);
      return false;
    }
    if (state.state != 2) {
      *error = "robot is not idle and ready (state=" +
               std::to_string(state.state) + ")";
      return false;
    }
    const auto finite = [](double value) { return std::isfinite(value); };
    if (!std::all_of(state.pose.begin(), state.pose.end(), finite) ||
        !std::all_of(state.joints.begin(), state.joints.end(), finite)) {
      *error = "robot feedback contains non-finite values";
      return false;
    }
    const double center_rad = DegreesToRadians(config_.j6_control.center_deg);
    const double hard_limit_rad =
        DegreesToRadians(config_.j6_control.hard_limit_deg);
    if (std::abs(state.joints[5] - center_rad) >= hard_limit_rad) {
      *error = "current J6 is at or beyond the hard limit";
      return false;
    }
    return true;
  }

  cv::Point2d CandidatePlaceMm(
      const RobotCommand& command,
      const YawPlacementCandidate& candidate) const {
    return cv::Point2d(
        candidate.place_mm.x + command.place_compensation_x_mm,
        candidate.place_mm.y + command.place_compensation_y_mm);
  }

  double CandidatePickYaw(const Pose6& start_pose) const {
    return config_.j6_control.continuity_enabled
               ? NormalizeYaw(start_pose[5])
               : NormalizeYaw(config_.move_service.pick_yaw_rad);
  }

  double CandidatePlaceYaw(
      double pick_yaw,
      const RobotCommand& command,
      const YawPlacementCandidate& candidate) const {
    return NormalizeYaw(
        pick_yaw + candidate.relative_place_yaw_rad +
        DegreesToRadians(command.place_compensation_yaw_deg));
  }

  WristBranchResult ResolveIkForPath(
      const Pose6& target, const Joint6& previous, int display_step,
      std::size_t sample_index, PreflightMetrics* metrics = nullptr) const {
    const ros::WallTime raw_started = ros::WallTime::now();
    const IkResult raw = planning_client_->SolvePose(target);
    if (metrics != nullptr) {
      ++metrics->ik_calls;
      metrics->kinematic_sec += SecondsSince(raw_started);
    }
    if (!raw.ok) {
      WristBranchResult failure;
      failure.reason = "IK failed: " + raw.message;
      return failure;
    }

    WristBranchResult result = ResolveContinuousWristBranch(
        previous, raw.joints, target,
        DegreesToRadians(config_.transfer_motion.max_joint_jump_deg),
        kMaxIkBranchAttempts,
        [this, &target, metrics] {
          const ros::WallTime retry_started = ros::WallTime::now();
          const IkResult retry = planning_client_->SolvePose(target);
          if (metrics != nullptr) {
            ++metrics->ik_calls;
            metrics->kinematic_sec += SecondsSince(retry_started);
          }
          return InverseJointCheck{retry.ok, retry.joints, retry.message};
        },
        [this, metrics](const Joint6& candidate) {
          const ros::WallTime fk_started = ros::WallTime::now();
          const FkResult fk = planning_client_->SolveJoints(candidate);
          if (metrics != nullptr) {
            ++metrics->fk_calls;
            metrics->kinematic_sec += SecondsSince(fk_started);
          }
          return ForwardPoseCheck{fk.ok, fk.pose, fk.message};
        },
        [this](const Joint6& candidate, std::string* reason) {
          const double center =
              DegreesToRadians(config_.j6_control.center_deg);
          const double distance = std::abs(candidate[5] - center);
          const double hard_limit =
              DegreesToRadians(config_.j6_control.hard_limit_deg);
          if (distance >= hard_limit) {
            if (reason != nullptr) {
              *reason = "IK branch reaches the hard J6 limit";
            }
            return false;
          }
          const double planning_limit =
              EffectiveJ6PlanningLimitRad(config_.j6_control);
          if (config_.j6_control.safety_enabled &&
              distance >= planning_limit) {
            if (reason != nullptr) {
              *reason = "IK branch leaves the J6 planning corridor";
            }
            return false;
          }
          return true;
        });
    if (result.repaired) {
      ROS_INFO_STREAM(
          "FK-proven IK branch retry step=" << display_step
          << " sample=" << sample_index
          << " raw_j4_deg=" << raw.joints[3] * kRadToDeg
          << " selected_j4_deg=" << result.joints[3] * kRadToDeg
          << " raw_j6_deg=" << raw.joints[5] * kRadToDeg
          << " selected_j6_deg=" << result.joints[5] * kRadToDeg
          << " fk_xyz_error_mm=" << result.max_position_error_mm
          << " fk_rotation_error_deg="
          << result.max_orientation_error_rad * kRadToDeg);
    }
    return result;
  }

  RobotCommand ResolveYawOptionCommand(
      const RobotCommand& source, std::size_t semantic_index,
      const Pose6& start_pose, bool unwind_performed) const {
    RobotCommand prepared = source;
    const YawPlacementCandidate& semantic =
        source.yaw_candidates[semantic_index];
    prepared.pick_yaw_rad = CandidatePickYaw(start_pose);
    prepared.place_yaw_rad = CandidatePlaceYaw(
        prepared.pick_yaw_rad, source, semantic);
    prepared.place_board = semantic.place_board;
    prepared.place_mm = CandidatePlaceMm(source, semantic);
    prepared.place_yaw_equivalence_delta_rad =
        semantic.equivalence_delta_rad;
    prepared.place_reference_adjusted =
        semantic.place_reference_adjusted;
    prepared.previous_yaw_rad = start_pose[5];
    prepared.yaw_delta_total_rad =
        ShortestYawDelta(start_pose[5], prepared.place_yaw_rad);
    prepared.yaw_continuity_selected =
        config_.j6_control.continuity_enabled;
    prepared.unwind_performed_before = unwind_performed;
    return prepared;
  }

  bool CheckJointCandidatePath(
      const std::vector<Joint6>& path, double speed_deg_s,
      double acc_deg_s2, const std::string& label,
      PreflightMetrics* metrics) const {
    if (!config_.transfer_motion.preflight_enabled) {
      ROS_WARN_STREAM_THROTTLE(
          5.0, label << ": controller path check disabled by config");
      return true;
    }
    const ros::WallTime started = ros::WallTime::now();
    const PathCheckResult check = planning_client_->CheckJointPath(
        path, DegreesToRadians(speed_deg_s), DegreesToRadians(acc_deg_s2));
    if (metrics != nullptr) {
      ++metrics->joint_check_calls;
      metrics->controller_sec += SecondsSince(started);
    }
    if (!check.ok) {
      ROS_ERROR_STREAM(label << " failed: ret=" << check.controller_ret
                       << ", waypoint=" << check.failing_index
                       << ", only_check_result=" << check.only_check_result
                       << ", message=" << check.message);
      return false;
    }
    return true;
  }

  PathCheckResult CheckMotionCandidatePath(
      const ControllerMotionPlan& plan, const std::string& label,
      PreflightMetrics* metrics) const {
    if (!config_.transfer_motion.preflight_enabled) {
      ROS_WARN_STREAM_THROTTLE(
          5.0, label << ": controller path check disabled by config");
      PathCheckResult skipped;
      skipped.ok = true;
      skipped.message = "controller path check disabled";
      return skipped;
    }
    std::vector<ControllerMotionSegment> segments;
    segments.reserve(plan.segments.size());
    for (const ControllerMotionPlanSegment& segment : plan.segments) {
      segments.push_back(segment.motion);
    }
    const ros::WallTime started = ros::WallTime::now();
    const PathCheckResult check =
        planning_client_->CheckMotionPath(segments);
    if (metrics != nullptr) {
      ++metrics->motion_check_calls;
      metrics->controller_sec += SecondsSince(started);
    }
    if (!check.ok) {
      ROS_ERROR_STREAM(label << " failed: ret=" << check.controller_ret
                       << ", segment=" << check.failing_index
                       << ", only_check_result=" << check.only_check_result
                       << ", message=" << check.message);
    }
    return check;
  }

  bool FallBackOrRejectJointTransfer(RobotCommand* command,
                                     const std::string& reason) const {
    command->use_joint_transfer = false;
    if (config_.transfer_motion.fallback_before_pick) {
      command->transfer_mode = "cartesian_fallback";
      ROS_WARN_STREAM("step " << DisplayStepIndex(command->step_index)
                      << " joint transfer unavailable before suction; "
                         "using checked Cartesian transfer: "
                      << reason);
      return true;
    }
    command->transfer_mode = "joint_rejected";
    ROS_ERROR_STREAM("step " << DisplayStepIndex(command->step_index)
                     << " rejected before suction because joint transfer "
                        "is required: "
                     << reason);
    return false;
  }

  static bool SamePose(const Pose6& left, const Pose6& right) {
    for (std::size_t index = 0; index < left.size(); ++index) {
      if (std::abs(left[index] - right[index]) > 1e-6) {
        return false;
      }
    }
    return true;
  }

  static bool FindResolvedJoints(const AdaptiveJ6Result& resolved,
                                 const Pose6& pose, Joint6* joints) {
    for (std::size_t offset = resolved.poses.size(); offset > 0; --offset) {
      const std::size_t index = offset - 1;
      if (SamePose(resolved.poses[index], pose)) {
        *joints = resolved.joints[index];
        return true;
      }
    }
    return false;
  }

  bool ConfigureJointTransfer(
      const Joint6& start_joints,
      const std::array<Pose6, 6>& waypoints,
      const AdaptiveJ6Result& resolved,
      RobotCommand* command) const {
    command->use_joint_transfer = false;
    command->transfer_mode = "cartesian";
    if (!config_.transfer_motion.enabled ||
        config_.transfer_motion.mode != "joint_ik") {
      return true;
    }

    Joint6 lift_joints{};
    Joint6 approach_joints{};
    if (!FindResolvedJoints(resolved, waypoints[2], &lift_joints)) {
      return FallBackOrRejectJointTransfer(
          command, "pick-lift joints are missing from validated path");
    }
    if (!FindResolvedJoints(resolved, waypoints[3], &approach_joints)) {
      return FallBackOrRejectJointTransfer(
          command, "place-approach joints are missing from validated path");
    }

    const JointTransferPlan transfer = PlanJointTransfer(
        config_.j6_control, config_.transfer_motion, start_joints,
        lift_joints, approach_joints);
    if (!transfer.ok) {
      return FallBackOrRejectJointTransfer(command, transfer.reason);
    }
    command->use_joint_transfer = true;
    command->transfer_joints = transfer.transfer_joints;
    command->transfer_mode = "joint_ik";
    return true;
  }

  void PublishPreflightStatus(const std::string& segment, int step_index,
                              const std::string& message,
                              const std::string& error_code = "") const {
    letbe::ExecutionStatus status;
    status.header.stamp = ros::Time::now();
    status.source = "planner_node";
    status.step_index = step_index;
    status.segment = segment;
    status.carrying = false;
    status.transfer_mode = "global_j6";
    status.error_code = error_code;
    status.message = message;
    planning_status_pub_.publish(status);
  }

  AdaptiveJ6Options AdaptiveOptions() const {
    AdaptiveJ6Options options;
    options.minimum_translation_mm =
        config_.j6_control.cartesian_sample_translation_mm;
    options.minimum_rotation_rad = DegreesToRadians(
        config_.j6_control.cartesian_sample_rotation_deg);
    options.coarse_translation_mm =
        std::max(120.0, options.minimum_translation_mm);
    options.coarse_rotation_rad = std::max(
        DegreesToRadians(30.0), options.minimum_rotation_rad);
    options.max_joint_jump_rad = DegreesToRadians(
        config_.transfer_motion.max_joint_jump_deg);
    options.midpoint_j6_tolerance_rad = options.minimum_rotation_rad;
    options.j6_center_rad =
        DegreesToRadians(config_.j6_control.center_deg);
    const double hard_limit =
        DegreesToRadians(config_.j6_control.hard_limit_deg);
    options.planning_limit_rad =
        EffectiveJ6PlanningLimitRad(config_.j6_control);
    options.hard_limit_rad = hard_limit;
    return options;
  }

  bool BuildFinalistTransition(
      const RobotCommand& source, std::size_t semantic_index,
      const Pose6& start_pose, const Joint6& start_joints,
      bool unwind_before, J6RunTransition* transition,
      PreflightMetrics* metrics, std::string* error) const {
    if (semantic_index >= source.yaw_candidates.size()) {
      *error = "semantic yaw index is out of range";
      return false;
    }
    RobotCommand concrete = ResolveYawOptionCommand(
        source, semantic_index, start_pose, unwind_before);
    const std::array<Pose6, 6> waypoint_array = BuildPickPlaceWaypoints(
        config_.move_service, concrete.pick_mm, concrete.place_mm,
        concrete.pick_yaw_rad, concrete.place_yaw_rad);
    const std::vector<Pose6> waypoint_poses(waypoint_array.begin(),
                                           waypoint_array.end());
    std::size_t sample_index = 0;
    const AdaptiveJ6Result resolved = ResolveAdaptiveJ6Path(
        start_pose, waypoint_poses, start_joints, AdaptiveOptions(),
        [this, &source, &sample_index, metrics](
            const Pose6& pose, const Joint6& previous) {
          ++sample_index;
          const WristBranchResult result = ResolveIkForPath(
              pose, previous, DisplayStepIndex(source.step_index),
              sample_index, metrics);
          AdaptiveResolvedPoint point;
          point.ok = result.ok;
          point.joints = result.joints;
          point.reason = result.reason;
          return point;
        });
    if (metrics != nullptr) {
      metrics->sample_count += resolved.poses.size();
    }
    if (!resolved.ok) {
      *error = resolved.reason;
      return false;
    }

    KinematicYawCandidate candidate;
    candidate.semantic_index = semantic_index;
    candidate.pick_yaw_rad = concrete.pick_yaw_rad;
    candidate.place_yaw_rad = concrete.place_yaw_rad;
    candidate.sampled_joints = resolved.joints;
    J6ControlConfig candidate_config = config_.j6_control;
    candidate_config.auto_unwind_enabled = false;
    const J6StepDecision safety = SelectJ6Step(
        candidate_config, config_.transfer_motion, start_joints,
        true, 0.0, false, {candidate});
    if (safety.code != J6DecisionCode::kUseCandidate) {
      *error = safety.reason;
      return false;
    }

    if (!ConfigureJointTransfer(start_joints, waypoint_array, resolved,
                                &concrete)) {
      *error = "high-level joint transfer is required but unavailable";
      return false;
    }

    transition->command = concrete;
    transition->planned_start_joints = start_joints;
    transition->final_pose = waypoint_array.back();
    transition->final_joints = resolved.joints.back();
    transition->checked_path = resolved.joints;
    transition->unwind_before = unwind_before;
    transition->cartesian_fallback =
        concrete.transfer_mode == "cartesian_fallback";
    transition->semantic_index = semantic_index;
    transition->maximum_absolute_j6_rad =
        resolved.maximum_absolute_j6_rad;

    Joint6 previous = start_joints;
    for (const Joint6& point : transition->checked_path) {
      for (std::size_t joint = 0; joint < point.size(); ++joint) {
        const double travel = std::abs(point[joint] - previous[joint]);
        transition->joint_travel_rad += travel;
        if (joint == 5) {
          transition->j6_travel_rad += travel;
        }
      }
      previous = point;
    }
    return true;
  }

  bool PreparePredictedUnwind(
      const Pose6& start_pose, const Joint6& start_joints,
      Pose6* unwind_pose, Joint6* unwind_joints,
      PreflightMetrics* metrics, std::string* error) const {
    if (!config_.j6_control.continuity_enabled ||
        !config_.j6_control.auto_unwind_enabled) {
      *error = "automatic unwind is disabled";
      return false;
    }
    if (start_pose[2] + config_.move_service.wait_position_tolerance_mm <
        config_.move_service.up_height_mm) {
      *error = "predicted unwind state is below safe height";
      return false;
    }

    *unwind_joints = start_joints;
    (*unwind_joints)[5] =
        DegreesToRadians(config_.j6_control.unwind_target_deg);
    const double center = DegreesToRadians(config_.j6_control.center_deg);
    const double hard = DegreesToRadians(config_.j6_control.hard_limit_deg);
    const double planning =
        DegreesToRadians(config_.j6_control.planning_limit_deg);
    if (std::abs(start_joints[5] - center) >= hard ||
        std::abs((*unwind_joints)[5] - center) >= hard ||
        (config_.j6_control.safety_enabled &&
         std::abs((*unwind_joints)[5] - center) >= planning)) {
      *error = "predicted unwind target violates configured J6 limits";
      return false;
    }
    const ros::WallTime fk_started = ros::WallTime::now();
    const FkResult fk = planning_client_->SolveJoints(*unwind_joints);
    if (metrics != nullptr) {
      ++metrics->fk_calls;
      metrics->kinematic_sec += SecondsSince(fk_started);
    }
    if (!fk.ok) {
      *error = "predicted unwind FK failed: " + fk.message;
      return false;
    }
    *unwind_pose = fk.pose;
    return true;
  }

  bool ValidateFinalist(
      const std::vector<RobotCommand>& commands,
      const YawRunPlan& semantic_plan,
      const RobotStateSnapshot& initial_state,
      FrozenJ6RunPlan* frozen, PreflightMetrics* metrics,
      std::string* error) const {
    if (semantic_plan.steps.size() != commands.size()) {
      *error = "semantic finalist has the wrong step count";
      return false;
    }

    frozen->steps.clear();
    frozen->final_state = J6RunSearchState{};
    frozen->final_state.pose = initial_state.pose;
    frozen->final_state.joints = initial_state.joints;
    Pose6 current_pose = initial_state.pose;
    Joint6 current_joints = initial_state.joints;

    for (std::size_t index = 0; index < commands.size(); ++index) {
      const std::size_t semantic_index =
          semantic_plan.steps[index].semantic_index;
      J6RunTransition transition;
      std::string direct_error;
      bool ok = BuildFinalistTransition(
          commands[index], semantic_index, current_pose, current_joints,
          false, &transition, metrics, &direct_error);
      if (!ok && config_.j6_control.continuity_enabled &&
          config_.j6_control.auto_unwind_enabled) {
        Pose6 unwind_pose{};
        Joint6 unwind_joints{};
        std::string unwind_error;
        if (PreparePredictedUnwind(
                current_pose, current_joints, &unwind_pose, &unwind_joints,
                metrics, &unwind_error)) {
          ok = BuildFinalistTransition(
              commands[index], semantic_index, unwind_pose, unwind_joints,
              true, &transition, metrics, &unwind_error);
        }
        if (!ok) {
          direct_error += "; unwind fallback: " + unwind_error;
        }
      }
      if (!ok) {
        frozen->deepest_step = index;
        *error = "step " + std::to_string(index + 1) +
                 " rejected: " + direct_error;
        return false;
      }
      transition.planned_unwind_start_joints = current_joints;
      frozen->steps.push_back(transition);
      current_pose = transition.final_pose;
      current_joints = transition.final_joints;
      frozen->final_state.next_step = index + 1;
      frozen->final_state.pose = current_pose;
      frozen->final_state.joints = current_joints;
      frozen->final_state.unwind_count +=
          transition.unwind_before ? 1u : 0u;
      frozen->final_state.cartesian_fallback_count +=
          transition.cartesian_fallback ? 1u : 0u;
      frozen->final_state.maximum_absolute_j6_rad = std::max(
          frozen->final_state.maximum_absolute_j6_rad,
          transition.maximum_absolute_j6_rad);
      frozen->final_state.total_j6_travel_rad += transition.j6_travel_rad;
      frozen->final_state.total_joint_travel_rad +=
          transition.joint_travel_rad;
      frozen->deepest_step = index + 1;

      std::ostringstream message;
      message << "整轮预检中 " << (index + 1) << "/" << commands.size()
              << "，仅验证最终候选";
      PublishPreflightStatus("preflight", static_cast<int>(index),
                             message.str());
    }

    for (std::size_t attempt = 0; attempt <= frozen->steps.size(); ++attempt) {
      const ControllerMotionPlan controller_plan = BuildControllerMotionPlan(
          frozen->steps, config_.move_service, config_.j6_control,
          config_.transfer_motion);
      const int last_step = frozen->steps.empty()
                                ? 0
                                : frozen->steps.back().command.step_index;
      PublishPreflightStatus(
          "controller_preflight", last_step,
          FormatControllerPreflightStatus(controller_plan.segments.size()));
      const PathCheckResult check = CheckMotionCandidatePath(
          controller_plan, "full-run mixed motion path", metrics);
      if (check.ok) {
        frozen->final_state.cartesian_fallback_count =
            static_cast<std::size_t>(std::count_if(
                frozen->steps.begin(), frozen->steps.end(),
                [](const J6RunTransition& step) {
                  return step.cartesian_fallback;
                }));
        break;
      }
      if (check.failing_index < 0 ||
          static_cast<std::size_t>(check.failing_index) >=
              controller_plan.segments.size()) {
        *error = "controller rejected the mixed path without a valid "
                 "failing segment";
        return false;
      }
      const ControllerMotionPlanSegment& failed =
          controller_plan.segments[check.failing_index];
      if (failed.role != ControllerMotionRole::kJointTransfer ||
          !config_.transfer_motion.fallback_before_pick) {
        *error = "controller rejected mixed segment " +
                 std::to_string(check.failing_index) + " at step " +
                 std::to_string(DisplayStepIndex(
                     failed.command_step_index)) +
                 ", only_check_result=" +
                 std::to_string(check.only_check_result);
        return false;
      }
      if (!ApplyJointTransferFallback(
              controller_plan,
              static_cast<std::size_t>(check.failing_index),
              &frozen->steps)) {
        *error = "failed joint-transfer segment cannot be mapped to its step";
        return false;
      }
      ROS_WARN_STREAM(
          "step " << DisplayStepIndex(failed.command_step_index)
                  << " joint transfer rejected by exact mixed preflight; "
                     "using Cartesian fallback before suction");
      if (attempt == frozen->steps.size()) {
        *error = "mixed path fallback attempts exceeded the step count";
        return false;
      }
    }
    frozen->ok = true;
    frozen->reason = "complete J6 run found";
    return true;
  }

  FrozenJ6RunPlan PreflightRun(
      const std::vector<RobotCommand>& commands) const {
    const ros::WallTime total_started = ros::WallTime::now();
    FrozenJ6RunPlan failure;
    PreflightMetrics metrics;
    if (commands.empty()) {
      failure.reason = "J6 preflight received no commands";
      return failure;
    }
    const RobotStateSnapshot state = ReadState();
    std::string error;
    if (!ValidatePlanningState(state, &error)) {
      failure.reason = "live state rejected: " + error;
      return failure;
    }

    const ros::WallTime logical_started = ros::WallTime::now();
    const std::vector<YawRunPlan> finalists = SearchYawRuns(
        commands, state.pose[5], config_.j6_control.continuity_enabled,
        kJ6RunFinalistCount, kJ6RunBeamWidth);
    metrics.logical_sec = SecondsSince(logical_started);
    if (finalists.empty()) {
      failure.reason = "semantic yaw search produced no complete plan";
      metrics.total_sec = SecondsSince(total_started);
      ROS_ERROR_STREAM(FormatPreflightMetrics(metrics));
      return failure;
    }

    std::string last_error;
    for (std::size_t finalist_index = 0;
         finalist_index < finalists.size(); ++finalist_index) {
      ++metrics.finalist_count;
      FrozenJ6RunPlan candidate;
      if (ValidateFinalist(commands, finalists[finalist_index], state,
                           &candidate, &metrics, &last_error)) {
        candidate.expanded_states = metrics.finalist_count;
        metrics.total_sec = SecondsSince(total_started);
        ROS_INFO_STREAM(FormatPreflightMetrics(metrics));
        for (const J6RunTransition& step : candidate.steps) {
          ROS_INFO_STREAM(
              "global J6 preflight selected step="
              << DisplayStepIndex(step.command.step_index)
              << ", candidate=" << step.semantic_index
              << ", unwind=" << (step.unwind_before ? "true" : "false")
              << ", transfer_mode=" << step.command.transfer_mode
              << ", final_j6_deg=" << step.final_joints[5] * kRadToDeg);
        }
        return candidate;
      }
      ROS_WARN_STREAM("J6 finalist " << finalist_index
                      << " rejected: " << last_error);
      failure.deepest_step = std::max(failure.deepest_step,
                                      candidate.deepest_step);
    }

    failure.expanded_states = metrics.finalist_count;
    failure.reason = last_error.empty()
                         ? "all semantic finalists were rejected"
                         : last_error;
    metrics.total_sec = SecondsSince(total_started);
    ROS_ERROR_STREAM(FormatPreflightMetrics(metrics));
    return failure;
  }

  void PublishPreflightSuccess(const FrozenJ6RunPlan& plan) const {
    std::ostringstream message;
    message << "整轮预检通过：" << plan.final_state.unwind_count
            << " 次解缠，"
            << plan.final_state.cartesian_fallback_count
            << " 次笛卡尔回退，最大 J6="
            << plan.final_state.maximum_absolute_j6_rad * kRadToDeg
            << "°，展开 " << plan.expanded_states << " 个状态";
    const int last_step = plan.steps.empty()
                              ? 0
                              : plan.steps.back().command.step_index;
    PublishPreflightStatus("preflight_complete", last_step, message.str());
  }

  void PublishPreflightFailure(const FrozenJ6RunPlan& plan,
                               std::size_t command_count) const {
    const std::size_t one_based_step =
        command_count == 0
            ? 0
            : std::min(plan.deepest_step + 1, command_count);
    std::ostringstream message;
    message << "整轮预检失败：第 " << one_based_step << " 步，"
            << plan.reason;
    const int step_index = one_based_step == 0
                               ? 0
                               : static_cast<int>(one_based_step - 1);
    PublishPreflightStatus("preflight_failed", step_index, message.str(),
                           "J6_PREFLIGHT_FAILED");
  }

  bool ExecuteUnwind(const RobotCommand& command,
                     const Joint6& planned_start_joints) {
    const RobotStateSnapshot before = ReadState();
    std::string error;
    if (!ValidatePlanningState(before, &error)) {
      ROS_ERROR_STREAM("unwind rejected: " << error);
      return false;
    }
    if (before.pose[2] + config_.move_service.wait_position_tolerance_mm <
        config_.move_service.up_height_mm) {
      ROS_ERROR_STREAM("unwind rejected below safe height: z="
                       << before.pose[2] << ", required="
                       << config_.move_service.up_height_mm);
      return false;
    }

    letbe::ExecutionStatus status;
    status.header.stamp = ros::Time::now();
    status.source = "planner_node";
    status.step_index = command.step_index;
    status.segment = "unwind";
    status.carrying = false;
    status.planned_unwind = true;
    status.transfer_mode = "joint_unwind";
    status.message = "executing pre-suction J6 unwind";
    planning_status_pub_.publish(status);

    Joint6 target = before.joints;
    target[5] = DegreesToRadians(config_.j6_control.unwind_target_deg);
    if (FrozenStartRequiresRecheck(
            planned_start_joints, before.joints,
            DegreesToRadians(config_.transfer_motion.joint_tolerance_deg)) &&
        !CheckJointCandidatePath(
            {target}, config_.j6_control.unwind_speed_deg_s,
            config_.j6_control.unwind_acc_deg_s2,
            "live-start pre-pick unwind recheck", nullptr)) {
      return false;
    }
    const MotionResult result = planning_client_->MoveJoints(
        target, config_.j6_control.unwind_speed_deg_s,
        config_.j6_control.unwind_acc_deg_s2,
        config_.j6_control.unwind_timeout_sec);
    if (!result.ok) {
      ROS_ERROR_STREAM("J6 unwind failed without retry: error="
                       << ToString(result.code)
                       << ", controller_ret=" << result.controller_ret
                       << ", message=" << result.message);
      return false;
    }
    const RobotStateSnapshot after = ReadState();
    const double actual = UnwrapNear(target[5], after.joints[5]);
    if (!std::isfinite(actual) ||
        std::abs(actual - target[5]) >
            DegreesToRadians(config_.j6_control.unwind_tolerance_deg)) {
      ROS_ERROR_STREAM("J6 unwind feedback verification failed: target_deg="
                       << config_.j6_control.unwind_target_deg
                       << ", actual_deg=" << actual * kRadToDeg);
      return false;
    }
    return true;
  }

  bool ExecuteFrozenStep(const J6RunTransition& step) {
    RobotStateSnapshot state = ReadState();
    std::string error;
    if (!ValidatePlanningState(state, &error)) {
      ROS_ERROR_STREAM("step " << DisplayStepIndex(step.command.step_index)
                       << " rejected before suction: " << error);
      return false;
    }

    if (step.unwind_before) {
      if (!config_.j6_control.continuity_enabled ||
          !config_.j6_control.auto_unwind_enabled ||
          !ExecuteUnwind(step.command, step.planned_unwind_start_joints)) {
        return false;
      }
      state = ReadState();
      if (!ValidatePlanningState(state, &error)) {
        ROS_ERROR_STREAM("step "
                         << DisplayStepIndex(step.command.step_index)
                         << " rejected after unwind: " << error);
        return false;
      }
    }

    KinematicYawCandidate frozen_path;
    frozen_path.semantic_index = step.semantic_index;
    frozen_path.sampled_joints = step.checked_path;
    const J6StepDecision live_check = ValidateFrozenJ6Path(
        config_.j6_control, config_.transfer_motion, state.joints, true,
        std::max(0.0, ros::WallTime::now().toSec() -
                          state.received_at_sec),
        frozen_path);
    if (live_check.code != J6DecisionCode::kUseCandidate) {
      ROS_ERROR_STREAM("step "
                       << DisplayStepIndex(step.command.step_index)
                       << " frozen path rejected from live feedback: "
                       << live_check.reason);
      return false;
    }
    if (FrozenStartRequiresRecheck(
            step.planned_start_joints, state.joints,
            DegreesToRadians(config_.transfer_motion.joint_tolerance_deg))) {
      ROS_WARN_STREAM("step "
                      << DisplayStepIndex(step.command.step_index)
                      << " live start differs from frozen start; "
                         "rechecking only this mixed-primitive step");
      J6RunTransition affected_step = step;
      affected_step.unwind_before = false;
      const ControllerMotionPlan affected_plan = BuildControllerMotionPlan(
          {affected_step}, config_.move_service, config_.j6_control,
          config_.transfer_motion);
      if (!CheckMotionCandidatePath(
              affected_plan,
              "step " + std::to_string(
                            DisplayStepIndex(step.command.step_index)) +
                  " live-start mixed recheck",
              nullptr).ok) {
        return false;
      }
    }
    return CallMoveOnce(step.command);
  }

  // The callback is intentionally strict:
  // 1. decode the frame
  // 2. ask VisionPipeline for structured facts
  // 3. enforce the 35-piece gate
  // 4. only then decide whether to execute
  void ImageCallback(const sensor_msgs::ImageConstPtr& msg) {
    bool expected = false;
    if (!running_.compare_exchange_strong(expected, true)) {
      return;
    }
    struct FlagReset {
      std::atomic_bool* flag;
      ~FlagReset() { flag->store(false); }
    } guard{&running_};
    if (stage_ == PlannerStage::kDone) {
      return;
    }
    if (stage_ != PlannerStage::kRequiredWaitVision &&
        stage_ != PlannerStage::kAdvancedWaitVision) {
      return;
    }
    if (!preflight_attempt_latch_.ShouldProcessFrame()) {
      return;
    }

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception& e) {
      ROS_ERROR_STREAM("cv_bridge conversion failed: " << e.what());
      return;
    }

    const bool advanced_stage = stage_ == PlannerStage::kAdvancedWaitVision;
    const int expected_total = CurrentExpectedTotal();
    VisionResult result;
    std::string error;
    const ros::WallTime vision_start = ros::WallTime::now();
    const bool process_ok = advanced_stage
                                ? pipeline_->ProcessAdvanced(
                                      cv_ptr->image, advanced_expected_total_,
                                      advanced_color_order_, &result, &error)
                                : pipeline_->Process(cv_ptr->image, &result, &error);
    const double vision_process_sec = SecondsSince(vision_start);
    if (!result.annotated.empty()) {
      annotated_pub_.publish(cv_bridge::CvImage(
          msg->header, sensor_msgs::image_encodings::BGR8,
          result.annotated).toImageMsg());
    }
    SaveDebugImages(result);
    const bool vision_confirmation_pending =
        config_.execution.wait_for_vision_window_confirm &&
        !vision_window_confirmed_;
    if (vision_confirmation_pending) {
      UpdateVisionConfirmWindow(result);
    }
    if (!process_ok) {
      ROS_ERROR_STREAM("vision pipeline failed: " << error);
      return;
    }

    ROS_INFO_STREAM_THROTTLE(
        1.0, "current detected count: " << result.total_targets << "/"
                              << expected_total
                              << (advanced_stage ? " [advanced]" : " [required]")
                              << ", placement_source="
                              << (result.tray_vision_enabled
                                      ? "visual_tray"
                                      : "static_place_transform")
                              << (result.tray_vision_enabled
                                      ? ", tray=" + result.tray_status +
                                            ", tray_points=" +
                                            std::to_string(result.tray_point_count) +
                                            "/140, tray_residual_px=" +
                                            std::to_string(
                                                result.tray_max_grid_residual_px)
                                      : ""));

    if (!result.execution_ready) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "execution blocked by vision gate: " << result.gate.block_reason
               << ", refined=" << result.gate.refinement_succeeded << "/"
               << result.gate.total_targets);
      return;
    }

    if (vision_confirmation_pending) {
      return;
    }

    // This gate is part of the project contract, not a temporary heuristic.
    // If the frame is incomplete, we would rather wait than drive the robot with
    // a half-trusted scene interpretation.
    if (result.total_targets != expected_total) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "execution gate not met yet, detected " << result.total_targets
                                                       << " pieces but need "
                                                       << expected_total);
      return;
    }

    ApplyRequiredPlaceStepCompensation(!advanced_stage, &result.commands);
    ROS_INFO_STREAM((advanced_stage ? "advanced" : "required")
                    << " gate passed, planner produced "
                    << result.placements.size() << " steps"
                    << ", vision_process="
                    << FormatSeconds(vision_process_sec));
    if (config_.path_optimization.log_summary) {
      ROS_INFO_STREAM(BuildPathOptimizationSummary(result.path_optimization));
    }
    ROS_INFO_STREAM("\n" << BuildCommandSummary(
                        result.commands,
                        config_.path_optimization.log_each_step));

    if (config_.execution.dry_run) {
      ROS_INFO("dry_run=true, skipping robot execution");
      FinishStageAfterPlan(advanced_stage);
      return;
    }

    if (!preflight_attempt_latch_.TryBegin()) {
      return;
    }
    execution_approval_gate_.Begin(ManualExecutionApprovalRequired(
        config_.execution.dry_run, config_.j6_control,
        config_.transfer_motion));

    if (config_.execution.go_home_after_analysis && !CallGoHome("after analysis")) {
      return;
    }

    if (config_.execution.prepare_arm_before_execute &&
        !PrepareArm("before execution")) {
      return;
    }

    const FrozenJ6RunPlan frozen = PreflightRun(result.commands);
    if (!frozen.ok) {
      preflight_attempt_latch_.MarkFailed();
      PublishPreflightFailure(frozen, result.commands.size());
      ROS_ERROR_STREAM("execution blocked by full-run J6 preflight: "
                       << frozen.reason);
      return;
    }
    PublishPreflightSuccess(frozen);

    execution_approval_gate_.MarkPreflightComplete();
    std::unique_lock<std::mutex> approval_lock(approval_wait_mutex_);
    if (execution_approval_gate_.awaiting()) {
      const int last_step = frozen.steps.empty()
                                ? 0
                                : frozen.steps.back().command.step_index;
      PublishPreflightStatus(
          "awaiting_execution", last_step,
          "整轮预检已通过，请在前端点击“开始执行”");
      ROS_WARN("full-run preflight passed; waiting for explicit execution authorization");
      while (ros::ok() && !execution_approval_gate_.authorized()) {
        approval_cv_.wait_for(approval_lock, std::chrono::seconds(1));
      }
      if (!ros::ok()) {
        ROS_WARN("execution authorization wait cancelled during shutdown");
        return;
      }
      approval_lock.unlock();

      std::string state_error;
      if (!ValidatePlanningState(ReadState(), &state_error)) {
        preflight_attempt_latch_.MarkFailed();
        PublishPreflightStatus(
            "preflight_failed", last_step,
            "开始执行前机械臂状态复核失败：" + state_error,
            "EXECUTION_STATE_REVALIDATION_FAILED");
        ROS_ERROR_STREAM("execution authorization rejected by live state revalidation: "
                         << state_error);
        return;
      }
    } else {
      approval_lock.unlock();
    }
    if (!execution_approval_gate_.ConsumeReady()) {
      preflight_attempt_latch_.MarkFailed();
      PublishPreflightStatus(
          "preflight_failed", 0,
          "执行授权状态无效，本轮已安全停止",
          "EXECUTION_AUTHORIZATION_INVALID");
      ROS_ERROR("execution approval could not be consumed");
      return;
    }

    StartTimingReport(advanced_stage, result);
    for (const J6RunTransition& step : frozen.steps) {
      if (!ExecuteFrozenStep(step)) {
        FinishTimingReport(false,
                           "step_" + std::to_string(DisplayStepIndex(
                                         step.command.step_index)) +
                               "_failed");
        ROS_ERROR_STREAM("execution failed at step "
                         << DisplayStepIndex(step.command.step_index));
        return;
      }
    }
    FinishTimingReport(true, "completed");

    ROS_INFO_STREAM((advanced_stage ? "advanced" : "required")
                    << " execution completed");
    if (config_.execution.go_home_after_finish) {
      CallGoHome("after finish");
    }
    FinishStageAfterPlan(advanced_stage);
  }

  int CurrentExpectedTotal() const {
    return stage_ == PlannerStage::kAdvancedWaitVision
               ? advanced_expected_total_
               : config_.vision.expected_total_targets;
  }

  void FinishStageAfterPlan(bool advanced_stage) {
    if (advanced_stage) {
      ROS_INFO("advanced task finished; planner will stop processing frames");
      stage_ = PlannerStage::kDone;
      run_completed_ = true;
      return;
    }

    if (!PromptAndPrepareAdvanced()) {
      stage_ = PlannerStage::kDone;
      run_completed_ = true;
      return;
    }
    ResetVisionConfirmation();
    preflight_attempt_latch_.Reset();
    stage_ = PlannerStage::kAdvancedWaitVision;
    run_completed_ = false;
    ROS_WARN("advanced task armed; wait for the confirmation window, then close it or press SPACE/ENTER/q to execute");
  }

  void ApplyRequiredPlaceStepCompensation(bool required_stage,
                                          std::vector<RobotCommand>* commands) const {
    if (!required_stage || commands == nullptr) {
      return;
    }
    for (RobotCommand& command : *commands) {
      const int step_number = DisplayStepIndex(command.step_index);
      if (step_number < 1 ||
          step_number > static_cast<int>(
                            config_.required_step_place_compensation.size())) {
        continue;
      }
      const StepPlaceCompensation& compensation =
          config_.required_step_place_compensation[static_cast<size_t>(
              step_number - 1)];
      command.place_compensation_x_mm = compensation.x_mm;
      command.place_compensation_y_mm = compensation.y_mm;
      command.place_compensation_yaw_deg = compensation.yaw_deg;
      command.place_compensation_applied =
          std::abs(compensation.x_mm) > 1e-9 ||
          std::abs(compensation.y_mm) > 1e-9 ||
          std::abs(compensation.yaw_deg) > 1e-9;
      command.place_mm.x += compensation.x_mm;
      command.place_mm.y += compensation.y_mm;
      command.place_yaw_rad += DegreesToRadians(compensation.yaw_deg);
      if (command.place_compensation_applied) {
        ROS_WARN_STREAM("required place compensation applied: step="
                        << step_number
                        << ", dx_mm=" << compensation.x_mm
                        << ", dy_mm=" << compensation.y_mm
                        << ", dyaw_deg=" << compensation.yaw_deg
                        << ", final_place_mm=(" << command.place_mm.x << ","
                        << command.place_mm.y << ")"
                        << ", final_place_yaw_rad=" << command.place_yaw_rad);
      }
    }
  }

  bool PromptAndPrepareAdvanced() {
    ROS_WARN("Required task completed. Enter advanced task? [Y/N]");
    std::string answer;
    if (!ReadOperatorLine(
            "\nRequired task completed. Enter advanced task? [Y/N]: ",
            &answer)) {
      ROS_WARN("stdin closed; advanced task skipped");
      return false;
    }
    answer = NormalizeToken(answer);
    if (answer != "Y" && answer != "YES") {
      ROS_INFO("advanced task skipped by operator");
      return false;
    }

    if (!ConfigureAdvancedTask()) {
      ROS_WARN("advanced task setup cancelled");
      return false;
    }

    return PrepareAdvancedVisionPose();
  }

  bool ConfigureAdvancedTask() {
    if (!ReadAdvancedExpectedTotal() || !ReadAdvancedColorOrder()) {
      return false;
    }

    ROS_WARN_STREAM("advanced task configured: expected_total="
                    << advanced_expected_total_
                    << ", color_order="
                    << FormatColorOrder(advanced_color_order_));
    return true;
  }

  bool ConfigureAdvancedTaskFromConfig() {
    if (config_.execution.advanced_expected_total <= 0 &&
        config_.execution.advanced_color_order.empty()) {
      return false;
    }
    if (config_.execution.advanced_expected_total < 1 ||
        config_.execution.advanced_expected_total > 35) {
      ROS_ERROR("execution/advanced_expected_total must be 1..35 for non-interactive advanced mode");
      return false;
    }

    std::vector<PieceColor> parsed;
    parsed.reserve(config_.execution.advanced_color_order.size());
    for (const std::string& token : config_.execution.advanced_color_order) {
      PieceColor color = PieceColor::UNKNOWN;
      if (!ParseColorToken(token, &color)) {
        ROS_ERROR_STREAM("invalid execution/advanced_color_order token: " << token);
        return false;
      }
      parsed.push_back(color);
    }
    if (parsed.empty()) {
      ROS_ERROR("execution/advanced_color_order must not be empty for non-interactive advanced mode");
      return false;
    }

    advanced_expected_total_ = config_.execution.advanced_expected_total;
    advanced_color_order_ = parsed;
    ROS_WARN_STREAM("advanced task configured from params: expected_total="
                    << advanced_expected_total_
                    << ", color_order="
                    << FormatColorOrder(advanced_color_order_));
    return true;
  }

  bool PrepareAdvancedVisionPose() {
    if (!config_.execution.dry_run) {
      if (config_.execution.go_home_before_vision) {
        if (!PrepareXArmForMotion("before advanced vision go_home") ||
            !CallGoHome("before advanced vision")) {
          return false;
        }
      }
      if (config_.execution.prepare_arm_before_vision &&
          !PrepareArm("before advanced vision")) {
        return false;
      }
    }
    return true;
  }

  bool ReadAdvancedExpectedTotal() {
    while (ros::ok()) {
      std::string line;
      if (!ReadOperatorLine(
              "Advanced expected total targets (1-35, or N to cancel): ",
              &line)) {
        return false;
      }
      const std::string normalized = NormalizeToken(line);
      if (normalized == "N" || normalized == "NO" || normalized == "CANCEL") {
        return false;
      }
      try {
        const int value = std::stoi(Trim(line));
        if (value >= 1 && value <= 35) {
          advanced_expected_total_ = value;
          return true;
        }
      } catch (const std::exception&) {
      }
      ROS_WARN("invalid advanced expected total; enter an integer from 1 to 35");
    }
    return false;
  }

  bool ReadAdvancedColorOrder() {
    ROS_WARN("Enter advanced color/type order using log color names. Recommended: include all 7 colors; colors with count=0 will be skipped.");
    ROS_WARN("Available: RED,BROWN,YELLOW,PURPLE,GREEN,BLUE,ORANGE");
    while (ros::ok()) {
      std::string line;
      if (!ReadOperatorLine("Advanced color order: ", &line)) {
        return false;
      }
      if (NormalizeToken(line) == "N" || NormalizeToken(line) == "CANCEL") {
        return false;
      }
      const std::vector<std::string> tokens = SplitOrderTokens(line);
      std::vector<PieceColor> parsed;
      bool ok = true;
      for (const std::string& token : tokens) {
        PieceColor color = PieceColor::UNKNOWN;
        if (!ParseColorToken(token, &color)) {
          ROS_WARN_STREAM("invalid color token in advanced order: " << token);
          ok = false;
          break;
        }
        parsed.push_back(color);
      }
      if (ok && !parsed.empty()) {
        advanced_color_order_ = parsed;
        return true;
      }
      ROS_WARN("invalid advanced order; example: RED,BROWN,YELLOW,PURPLE,GREEN,BLUE,ORANGE");
    }
    return false;
  }

  void ResetVisionConfirmation() {
    SafeDestroyVisionWindow("resetting vision confirmation");
    vision_window_confirmed_ = !config_.execution.wait_for_vision_window_confirm;
    vision_window_closed_ = false;
    vision_window_created_ = false;
    vision_window_ever_visible_ = false;
    vision_window_property_warned_ = false;
    vision_confirm_frame_count_ = 0;
  }

  void SafeDestroyVisionWindow(const std::string& reason) {
    if (!vision_window_created_) {
      return;
    }
    try {
      cv::destroyWindow(config_.execution.vision_confirm_window_name);
    } catch (const cv::Exception& e) {
      ROS_WARN_STREAM("failed to destroy vision confirmation window while "
                      << reason << ": " << e.what());
    }
    vision_window_created_ = false;
  }

  bool PrepareArm(const std::string& reason) {
    xarm_msgs::Move service;
    service.request.mvacc = static_cast<float>(config_.execution.prepare_mvacc);
    service.request.mvvelo = static_cast<float>(config_.execution.prepare_mvvelo);
    service.request.mvtime = static_cast<float>(config_.execution.prepare_mvtime);
    service.request.mvradii = static_cast<float>(config_.execution.prepare_mvradii);
    service.request.pose = config_.execution.standby_pose;
    nh_.setParam(config_.move_service.wait_for_finish_param, true);
    ROS_INFO_STREAM("moving arm to standby_pose " << reason << " using "
                                                  << config_.execution.prepare_move_service_name);
    if (!prepare_move_client_.waitForExistence(ros::Duration(5.0))) {
      ROS_ERROR_STREAM("standby move service is not available: "
                       << config_.execution.prepare_move_service_name);
      return false;
    }
    if (!prepare_move_client_.call(service)) {
      ROS_ERROR_STREAM("failed to call standby move service: "
                       << config_.execution.prepare_move_service_name);
      return false;
    }
    if (service.response.ret != 0) {
      ROS_ERROR_STREAM("standby move returned ret=" << service.response.ret
                                                    << " message=" << service.response.message);
      return false;
    }
    return true;
  }

  bool CallGoHome(const std::string& reason) {
    xarm_msgs::Move service;
    service.request.mvvelo = static_cast<float>(config_.move_service.go_home_mvvelo);
    service.request.mvacc = static_cast<float>(config_.move_service.go_home_mvacc);
    service.request.mvtime = static_cast<float>(config_.move_service.go_home_mvtime);
    nh_.setParam(config_.move_service.wait_for_finish_param, true);
    ROS_INFO_STREAM("calling go_home " << reason << ": "
                                       << config_.move_service.go_home_service);
    if (!go_home_client_.waitForExistence(ros::Duration(5.0))) {
      ROS_ERROR_STREAM("go_home service is not available: "
                       << config_.move_service.go_home_service);
      return false;
    }
    if (!go_home_client_.call(service)) {
      ROS_ERROR_STREAM("failed to call go_home service: "
                       << config_.move_service.go_home_service);
      return false;
    }
    if (service.response.ret != 0) {
      ROS_ERROR_STREAM("go_home returned ret=" << service.response.ret
                                               << " message=" << service.response.message);
      return false;
    }
    return true;
  }

  bool PrepareXArmForMotion(const std::string& reason) {
    if (!config_.execution.prepare_xarm_before_go_home) {
      return true;
    }
    ROS_INFO_STREAM("preparing xArm for motion " << reason
                                                << ": clear_err -> motion_ctrl -> set_mode 0 -> set_state 0");
    if (!CallClearErr()) {
      return false;
    }
    if (!CallMotionCtrlEnable()) {
      return false;
    }
    if (!CallSetInt16Service(set_mode_client_, config_.move_service.set_mode_service,
                             0, "set_mode")) {
      return false;
    }
    if (!CallSetInt16Service(set_state_client_, config_.move_service.set_state_service,
                             0, "set_state")) {
      return false;
    }
    return true;
  }

  bool CallClearErr() {
    xarm_msgs::ClearErr service;
    if (!clear_err_client_.waitForExistence(ros::Duration(5.0))) {
      ROS_ERROR_STREAM("clear_err service is not available: "
                       << config_.move_service.clear_err_service);
      return false;
    }
    if (!clear_err_client_.call(service)) {
      ROS_ERROR_STREAM("failed to call clear_err service: "
                       << config_.move_service.clear_err_service);
      return false;
    }
    if (service.response.ret != 0) {
      ROS_ERROR_STREAM("clear_err returned ret=" << service.response.ret
                                                 << " message=" << service.response.message);
      return false;
    }
    return true;
  }

  bool CallMotionCtrlEnable() {
    xarm_msgs::SetAxis service;
    service.request.id = 8;
    service.request.data = 1;
    if (!motion_ctrl_client_.waitForExistence(ros::Duration(5.0))) {
      ROS_ERROR_STREAM("motion_ctrl service is not available: "
                       << config_.move_service.motion_ctrl_service);
      return false;
    }
    if (!motion_ctrl_client_.call(service)) {
      ROS_ERROR_STREAM("failed to call motion_ctrl service: "
                       << config_.move_service.motion_ctrl_service);
      return false;
    }
    if (service.response.ret != 0) {
      ROS_ERROR_STREAM("motion_ctrl returned ret=" << service.response.ret
                                                   << " message=" << service.response.message);
      return false;
    }
    return true;
  }

  bool CallSetInt16Service(ros::ServiceClient& client,
                           const std::string& service_name,
                           int value,
                           const std::string& label) {
    xarm_msgs::SetInt16 service;
    service.request.data = static_cast<int16_t>(value);
    if (!client.waitForExistence(ros::Duration(5.0))) {
      ROS_ERROR_STREAM(label << " service is not available: " << service_name);
      return false;
    }
    if (!client.call(service)) {
      ROS_ERROR_STREAM("failed to call " << label << " service: " << service_name);
      return false;
    }
    if (service.response.ret != 0) {
      ROS_ERROR_STREAM(label << " returned ret=" << service.response.ret
                             << " message=" << service.response.message);
      return false;
    }
    return true;
  }

  void StartTimingReport(bool advanced_stage, const VisionResult& result) {
    FinishTimingReport(false, "interrupted_by_new_report");
    if (!config_.execution.timing_report_enabled) {
      return;
    }

    try {
      const std::string stage = advanced_stage ? "advanced" : "required";
      const std::string label =
          SanitizeFileToken(config_.execution.timing_report_label);
      const std::filesystem::path root(config_.execution.timing_report_output_dir);
      timing_report_.dir =
          root / ("path_time_" + stage + "_" + label + "_" + Stamp());
      std::filesystem::create_directories(timing_report_.dir);
      timing_report_.step_csv.open(timing_report_.dir / "path_time_steps.csv");
      if (!timing_report_.step_csv.is_open()) {
        ROS_WARN_STREAM("failed to open timing csv under "
                        << timing_report_.dir.string());
        timing_report_ = TimingReportState{};
        return;
      }

      timing_report_.step_csv << std::fixed << std::setprecision(3);
      timing_report_.step_csv
          << "step,color,success,move_once_sec,path_translation_mm,"
             "path_rotation_deg,pick_yaw_deg,place_yaw_deg,pick_x_mm,pick_y_mm,"
             "place_x_mm,place_y_mm,transfer_mode,transfer_motion_sec,"
             "transfer_start_j6_deg,transfer_end_j6_deg,"
             "transfer_max_abs_j6_deg,transfer_controller_ret\n";

      timing_report_.active = true;
      timing_report_.success = true;
      timing_report_.stage = stage;
      timing_report_.expected_steps = static_cast<int>(result.commands.size());
      timing_report_.start = ros::WallTime::now();
      for (const RobotCommand& command : result.commands) {
        timing_report_.planned_translation_mm += command.path_translation_mm;
        timing_report_.planned_rotation_deg += command.path_rotation_rad * kRadToDeg;
      }
      ROS_WARN_STREAM("path timing csv enabled: "
                      << (timing_report_.dir / "path_time_steps.csv").string());
    } catch (const std::exception& e) {
      ROS_WARN_STREAM("failed to start timing report: " << e.what());
      timing_report_ = TimingReportState{};
    }
  }

  void WriteTimingReportStep(const RobotCommand& command,
                             bool success,
                             double move_once_sec,
                             const std::string& transfer_mode,
                             double transfer_motion_sec,
                             double transfer_start_j6_rad,
                             double transfer_end_j6_rad,
                             double transfer_max_abs_j6_rad,
                             int transfer_controller_ret) {
    if (!timing_report_.active || !timing_report_.step_csv.is_open()) {
      return;
    }
    timing_report_.step_csv
        << DisplayStepIndex(command.step_index) << ","
        << PieceColorToString(command.placement.color) << ","
        << (success ? "true" : "false") << ","
        << move_once_sec << ","
        << command.path_translation_mm << ","
        << command.path_rotation_rad * kRadToDeg << ","
        << command.pick_yaw_rad * kRadToDeg << ","
        << command.place_yaw_rad * kRadToDeg << ","
        << command.pick_mm.x << ","
        << command.pick_mm.y << ","
        << command.place_mm.x << ","
        << command.place_mm.y << ","
        << transfer_mode << ","
        << transfer_motion_sec << ","
        << transfer_start_j6_rad * kRadToDeg << ","
        << transfer_end_j6_rad * kRadToDeg << ","
        << transfer_max_abs_j6_rad * kRadToDeg << ","
        << transfer_controller_ret << "\n";
    timing_report_.step_csv.flush();

    ++timing_report_.executed_steps;
    timing_report_.success = timing_report_.success && success;
    timing_report_.total_move_once_sec += move_once_sec;
    timing_report_.total_translation_mm += command.path_translation_mm;
    timing_report_.total_rotation_deg += command.path_rotation_rad * kRadToDeg;
  }

  void FinishTimingReport(bool success, const std::string& reason) {
    if (!timing_report_.active) {
      return;
    }
    timing_report_.success = timing_report_.success && success;
    if (timing_report_.step_csv.is_open()) {
      timing_report_.step_csv.close();
    }

    try {
      std::ofstream summary(timing_report_.dir / "path_time_summary.csv");
      summary << std::fixed << std::setprecision(3);
      summary
          << "label,stage,success,reason,executed_steps,expected_steps,"
             "total_move_once_sec,avg_step_sec,planned_translation_mm,"
             "executed_translation_mm,planned_rotation_deg,"
             "executed_rotation_deg,path_enabled,path_mode,translation_weight,"
             "rotation_weight,translation_norm_mm,rotation_norm_rad,"
             "suction_enabled\n";
      const double avg_step_sec =
          timing_report_.executed_steps > 0
              ? timing_report_.total_move_once_sec /
                    static_cast<double>(timing_report_.executed_steps)
              : 0.0;
      summary << SanitizeFileToken(config_.execution.timing_report_label) << ","
              << timing_report_.stage << ","
              << (timing_report_.success ? "true" : "false") << ","
              << reason << ","
              << timing_report_.executed_steps << ","
              << timing_report_.expected_steps << ","
              << timing_report_.total_move_once_sec << ","
              << avg_step_sec << ","
              << timing_report_.planned_translation_mm << ","
              << timing_report_.total_translation_mm << ","
              << timing_report_.planned_rotation_deg << ","
              << timing_report_.total_rotation_deg << ","
              << (config_.path_optimization.enabled ? "true" : "false") << ","
              << config_.path_optimization.mode << ","
              << config_.path_optimization.translation_weight << ","
              << config_.path_optimization.rotation_weight << ","
              << config_.path_optimization.translation_norm_mm << ","
              << config_.path_optimization.rotation_norm_rad << ","
              << (config_.move_service.suction_enabled ? "true" : "false")
              << "\n";
      ROS_WARN_STREAM("path timing summary saved: "
                      << (timing_report_.dir / "path_time_summary.csv").string());
    } catch (const std::exception& e) {
      ROS_WARN_STREAM("failed to finish timing report: " << e.what());
    }
    timing_report_ = TimingReportState{};
  }

  bool CallMoveOnce(const RobotCommand& command) {
    letbe::Move_once service;
    service.request.x1 = static_cast<float>(command.pick_mm.x);
    service.request.y1 = static_cast<float>(command.pick_mm.y);
    service.request.x2 = static_cast<float>(command.place_mm.x);
    service.request.y2 = static_cast<float>(command.place_mm.y);
    service.request.angle = static_cast<float>(command.place_yaw_rad);
    service.request.pick_angle = static_cast<float>(command.pick_yaw_rad);
    service.request.step_index = command.step_index;
    service.request.use_joint_transfer = command.use_joint_transfer;
    service.request.transfer_joints.assign(command.transfer_joints.begin(),
                                           command.transfer_joints.end());
    if (!command.use_joint_transfer) {
      service.request.transfer_joints.clear();
    }
    service.request.selected_equivalent_deg = static_cast<float>(
        command.place_yaw_equivalence_delta_rad * kRadToDeg);
    service.request.unwind_performed_before =
        command.unwind_performed_before;

    letbe::ExecutionStatus planning_status;
    planning_status.header.stamp = ros::Time::now();
    planning_status.source = "planner_node";
    planning_status.step_index = command.step_index;
    planning_status.segment = "prepared";
    planning_status.carrying = false;
    planning_status.selected_equivalent_deg =
        service.request.selected_equivalent_deg;
    planning_status.planned_unwind = command.unwind_performed_before;
    planning_status.transfer_mode = command.transfer_mode;
    planning_status.message = command.unwind_performed_before
                                  ? "executing frozen step after planned J6 unwind"
                                  : "executing frozen full-run plan";
    planning_status_pub_.publish(planning_status);

    ROS_INFO_STREAM("executing step=" << DisplayStepIndex(command.step_index)
                                 << " color="
                                 << PieceColorToString(command.placement.color));
    if (config_.yaw_continuity.log_each_command) {
      ROS_INFO_STREAM("yaw plan: step=" << DisplayStepIndex(command.step_index)
                      << ", mode="
                      << (command.yaw_continuity_selected ? "continuous" : "legacy")
                      << ", prev=" << command.previous_yaw_rad
                      << ", raw_place=" << command.raw_place_yaw_rad
                      << ", pick=" << command.pick_yaw_rad
                      << ", place=" << command.place_yaw_rad
                      << ", delta_total=" << command.yaw_delta_total_rad);
    }
    const ros::WallTime step_start = ros::WallTime::now();
    if (!move_once_client_.call(service)) {
      const double step_sec = SecondsSince(step_start);
      WriteTimingReportStep(command, false, step_sec, command.transfer_mode,
                            0.0, 0.0, 0.0, 0.0, 0);
      ROS_ERROR_STREAM("failed to call Move_once service: "
                       << config_.execution.move_service_name
                       << ", step_time=" << FormatSeconds(step_sec));
      return false;
    }
    if (!service.response.result) {
      const double step_sec = SecondsSince(step_start);
      WriteTimingReportStep(
          command, false, step_sec, command.transfer_mode,
          service.response.transfer_motion_sec,
          service.response.transfer_start_j6_rad,
          service.response.transfer_end_j6_rad,
          service.response.transfer_max_abs_j6_rad,
          service.response.transfer_controller_ret);
      ROS_ERROR_STREAM("Move_once failed at step="
                       << DisplayStepIndex(command.step_index)
                       << ", error_code=" << service.response.error_code
                       << ", message=" << service.response.message
                       << ", transfer_mode="
                       << service.response.transfer_mode
                       << ", final_j6=" << service.response.final_j6_rad
                       << ", step_time=" << FormatSeconds(step_sec));
      return false;
    }
    const double step_sec = SecondsSince(step_start);
    WriteTimingReportStep(
        command, true, step_sec, command.transfer_mode,
        service.response.transfer_motion_sec,
        service.response.transfer_start_j6_rad,
        service.response.transfer_end_j6_rad,
        service.response.transfer_max_abs_j6_rad,
        service.response.transfer_controller_ret);
    ROS_INFO_STREAM("step timing: step=" << DisplayStepIndex(command.step_index)
                    << ", color=" << PieceColorToString(command.placement.color)
                    << ", move_once=" << FormatSeconds(step_sec)
                    << ", transfer_mode=" << command.transfer_mode
                    << ", transfer="
                    << FormatSeconds(service.response.transfer_motion_sec));
    return true;
  }

  void UpdateVisionConfirmWindow(const VisionResult& result) {
    if (vision_window_closed_) {
      vision_window_confirmed_ = result.execution_ready;
      return;
    }

    const std::string& window_name = config_.execution.vision_confirm_window_name;
    if (!vision_window_created_) {
      cv::namedWindow(window_name, cv::WINDOW_NORMAL);
      vision_window_created_ = true;
      ROS_WARN_STREAM("waiting for manual vision confirmation. Close window '"
                      << window_name << "' after detection is stable; robot will not move before that.");
    }

    cv::Mat display = result.annotated.clone();
    if (!display.empty()) {
      const int expected_total = CurrentExpectedTotal();
      const std::string count_text =
          "detected " + std::to_string(result.total_targets) + "/" +
          std::to_string(expected_total);
      const std::string action_text =
          result.execution_ready
              ? "close this window to start execution"
              : "execution blocked: " + result.gate.block_reason;
      const std::string key_text =
          result.execution_ready
              ? "or press SPACE / ENTER / q to start"
              : "VISION BLOCKED - keys ignored until gate ready";
      cv::putText(display, count_text, cv::Point(20, display.rows - 48),
                  cv::FONT_HERSHEY_SIMPLEX, 0.75,
                  result.execution_ready
                      ? cv::Scalar(0, 255, 0)
                      : cv::Scalar(0, 0, 255),
                  2, cv::LINE_AA);
      cv::putText(display, action_text, cv::Point(20, display.rows - 18),
                  cv::FONT_HERSHEY_SIMPLEX, 0.65, cv::Scalar(0, 255, 255), 2,
                  cv::LINE_AA);
      cv::putText(display, key_text,
                  cv::Point(20, display.rows - 78), cv::FONT_HERSHEY_SIMPLEX,
                  0.65, cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
      cv::imshow(window_name, display);
    }

    ++vision_confirm_frame_count_;
    const int key = cv::waitKey(30);
    if (key == 'q' || key == 'Q' || key == ' ' || key == 10 || key == 13) {
      if (!result.execution_ready) {
        ROS_WARN_THROTTLE(1.0, "vision confirmation ignored while execution is blocked");
        return;
      }
      vision_window_closed_ = true;
      vision_window_confirmed_ = true;
      SafeDestroyVisionWindow("manual confirmation");
      ROS_WARN("vision manually confirmed by key; execution may start on the next valid full-detection frame");
      return;
    }

    const double visible =
        cv::getWindowProperty(window_name, cv::WND_PROP_VISIBLE);
    if (visible >= 1.0) {
      vision_window_ever_visible_ = true;
      return;
    }

    // Some HighGUI backends report WND_PROP_VISIBLE as 0 immediately after
    // namedWindow(), before the window has actually been exposed. Do not treat
    // that first false value as a close event, otherwise the robot can start from
    // the first camera frame. Once the window has really been visible, closing it
    // is accepted. If the backend never reports visibility, the key path above is
    // the safe manual confirmation path.
    if (vision_window_ever_visible_ && visible < 1.0) {
      if (!result.execution_ready) {
        vision_window_created_ = false;
        vision_window_ever_visible_ = false;
        ROS_WARN_THROTTLE(
            1.0, "blocked vision confirmation window closed; recreating on next frame");
        return;
      }
      vision_window_closed_ = true;
      vision_window_confirmed_ = true;
      ROS_WARN("vision confirmation window closed; execution may start on the next valid full-detection frame");
      return;
    }

    if (visible < 0.0 && !vision_window_property_warned_) {
      vision_window_property_warned_ = true;
      ROS_WARN("OpenCV window visibility property is unsupported here; press SPACE, ENTER, or q in the confirmation window to start execution");
    }
  }

  void SaveDebugImages(const VisionResult& result) const {
    // Persisting debug artifacts is deliberately cheap compared with the cost of
    // debugging a bad placement without knowing what the system believed it saw.
    if (!config_.vision.save_debug_images) {
      return;
    }
    try {
      std::filesystem::create_directories(config_.vision.debug_output_dir);
      const std::string stamp = std::to_string(ros::Time::now().toNSec());
      const std::filesystem::path root(config_.vision.debug_output_dir);
      const auto write = [&](const std::string& stage, const cv::Mat& image) {
        if (!image.empty()) {
          cv::imwrite((root / (stamp + "_" + stage + ".png")).string(), image);
        }
      };
      write("00_raw", result.raw_image);
      write("01_working", result.working_image);
      write("02_preprocessed_kmeans", result.preprocessed_image);
      write("03_gray", result.gray_image);
      write("04_otsu_binary", result.otsu_mask);
      write("05_inverted", result.inverted_mask);
      write("06_final_mask", result.binary_mask);
      write("07_topface", result.top_face_mask);
      write("08_annotated", result.annotated);
    } catch (const std::exception& e) {
      ROS_WARN_STREAM("failed to save debug images: " << e.what());
    }
  }

  struct TimingReportState {
    bool active = false;
    bool success = true;
    int expected_steps = 0;
    int executed_steps = 0;
    double total_move_once_sec = 0.0;
    double total_translation_mm = 0.0;
    double total_rotation_deg = 0.0;
    double planned_translation_mm = 0.0;
    double planned_rotation_deg = 0.0;
    std::string stage;
    std::filesystem::path dir;
    std::ofstream step_csv;
    ros::WallTime start;
  };

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_sub_;
  image_transport::Publisher annotated_pub_;
  ros::Publisher planning_status_pub_;
  ros::ServiceServer authorize_execution_server_;
  ros::ServiceClient move_once_client_;
  ros::ServiceClient prepare_move_client_;
  ros::ServiceClient go_home_client_;
  ros::ServiceClient clear_err_client_;
  ros::ServiceClient motion_ctrl_client_;
  ros::ServiceClient set_mode_client_;
  ros::ServiceClient set_state_client_;
  ros::ServiceClient solve_ik_client_;
  ros::ServiceClient solve_fk_client_;
  ros::ServiceClient check_cartesian_path_client_;
  ros::ServiceClient check_motion_path_client_;
  ros::ServiceClient check_joint_path_client_;
  ros::ServiceClient move_joint_client_;
  ros::Subscriber state_sub_;

  AppConfig config_;
  std::unique_ptr<VisionPipeline> pipeline_;
  std::unique_ptr<XarmPlanningClient> planning_client_;
  mutable std::mutex state_mutex_;
  RobotStateSnapshot state_;
  PlannerStage stage_ = PlannerStage::kRequiredWaitVision;
  int advanced_expected_total_ = 0;
  std::vector<PieceColor> advanced_color_order_;
  std::atomic_bool running_{false};
  PreflightAttemptLatch preflight_attempt_latch_;
  ExecutionApprovalGate execution_approval_gate_;
  std::mutex approval_wait_mutex_;
  std::condition_variable approval_cv_;
  bool run_completed_ = false;
  bool vision_window_created_ = false;
  bool vision_window_closed_ = false;
  bool vision_window_confirmed_ = false;
  bool vision_window_ever_visible_ = false;
  bool vision_window_property_warned_ = false;
  int vision_confirm_frame_count_ = 0;
  TimingReportState timing_report_;
};

}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "planner_node");
  letbe::PlannerNode node;
  if (!node.Init()) {
    return 1;
  }
  ros::MultiThreadedSpinner spinner(2);
  spinner.spin();
  return 0;
}
