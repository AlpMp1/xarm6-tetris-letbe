#include <algorithm>
#include <array>
#include <cstdint>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <ros/ros.h>
#include <xarm_msgs/Move.h>
#include <xarm_msgs/RobotMsg.h>
#include <xarm_msgs/SetDigitalIO.h>
#include <xarm_msgs/SetInt16.h>

#include "letbe/ExecutionStatus.h"
#include "letbe/Move_once.h"
#include "letbe/arrival_monitor.h"
#include "letbe/execution_route.h"
#include "letbe/joint_transfer_candidates.h"
#include "letbe/motion_sequence.h"
#include "letbe/pipeline_start_gate.h"
#include "letbe/pick_place_waypoints.h"
#include "letbe/runtime_config.h"
#include "letbe/xarm_planning_client.h"

namespace letbe {
namespace {

constexpr double kPi = 3.14159265358979323846;

MotionResult SuccessfulResult(const RobotStateSnapshot& state) {
  MotionResult result;
  result.ok = true;
  result.final_state = state;
  return result;
}

MotionResult FailedResult(MotionErrorCode code, const std::string& message,
                          int controller_ret,
                          const RobotStateSnapshot& state) {
  MotionResult result;
  result.code = code;
  result.controller_ret = controller_ret;
  result.message = message;
  result.final_state = state;
  return result;
}

bool PoseIsFinite(const Pose6& pose) {
  for (const double value : pose) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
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

}  // namespace

class MoveServiceNode {
 public:
  MoveServiceNode() : nh_(), pnh_("~") {}

  bool Init() {
    std::string error;
    if (!LoadConfig(pnh_, &config_, &error)) {
      ROS_ERROR_STREAM("failed to load config: " << error);
      return false;
    }

    pose_sub_ = nh_.subscribe(config_.move_service.pose_topic, 10,
                              &MoveServiceNode::PoseCallback, this);
    move_lineb_client_ =
        nh_.serviceClient<xarm_msgs::Move>(
            config_.move_service.move_lineb_service);
    move_joint_blended_client_ = nh_.serviceClient<xarm_msgs::Move>(
        RobotServiceName(config_.robot.ros_namespace, "move_jointb"));
    check_joint_path_client_ = nh_.serviceClient<xarm_msgs::CheckJointPath>(
        RobotServiceName(config_.robot.ros_namespace, "check_joint_path"));
    set_state_client_ = nh_.serviceClient<xarm_msgs::SetInt16>(
        config_.move_service.set_state_service);
    go_home_client_ = nh_.serviceClient<xarm_msgs::Move>(
        config_.move_service.go_home_service);
    suction_client_ = nh_.serviceClient<xarm_msgs::SetDigitalIO>(
        config_.move_service.suction_service);
    execution_status_pub_ =
        nh_.advertise<letbe::ExecutionStatus>("/letbe/execution_status", 10,
                                              true);
    service_ = nh_.advertiseService(config_.move_service.move_once_service,
                                    &MoveServiceNode::HandleMove, this);

    XarmPlanningCalls planning_calls;
    planning_calls.move_joint_blended = [this](xarm_msgs::Move* service) {
      SetDriverWait(false);
      return service != nullptr && move_joint_blended_client_.call(*service);
    };
    planning_calls.move_line_blended = [this](xarm_msgs::Move* service) {
      SetDriverWait(false);
      return service != nullptr && move_lineb_client_.call(*service);
    };
    planning_calls.check_joint_path = [this](
                                              xarm_msgs::CheckJointPath* service) {
      return service != nullptr && check_joint_path_client_.call(*service);
    };
    planning_calls.stop_motion = [this] {
      return RequestControllerStop("blended transfer failure");
    };
    planning_calls.read_state = [this] { return ReadState(); };
    planning_calls.now_sec = [] { return ros::WallTime::now().toSec(); };
    planning_calls.sleep_sec = [](double seconds) {
      ros::WallDuration(seconds).sleep();
    };
    planning_calls.keep_running = [] { return ros::ok(); };
    XarmPlanningOptions planning_options;
    planning_options.feedback_timeout_sec =
        config_.move_service.feedback_timeout_sec;
    planning_client_ = std::make_unique<XarmPlanningClient>(
        std::move(planning_calls), planning_options);

    // The xArm driver's own wait can block independently of this node. Every
    // motion is therefore submitted asynchronously and bounded here from live
    // xarm_states feedback.
    SetDriverWait(false);
    if (config_.move_service.go_home_on_start && !CallGoHome()) {
      return false;
    }

    ROS_INFO_STREAM("reliable executor ready: service="
                    << config_.move_service.move_once_service
                    << ", feedback=" << config_.move_service.pose_topic
                    << ", timeout="
                    << config_.move_service.wait_timeout_sec
                    << "s, execution_policy="
                    << (config_.move_service.pipelined_execution_enabled
                            ? "pipelined"
                            : "strict"));
    return true;
  }

 private:
  void PoseCallback(const xarm_msgs::RobotMsg::ConstPtr& msg) {
    if (msg->pose.size() < 6 || msg->angle.size() < 6) {
      return;
    }
    RobotStateSnapshot snapshot;
    snapshot.available = true;
    for (std::size_t i = 0; i < 6; ++i) {
      snapshot.pose[i] = msg->pose[i];
      snapshot.joints[i] = msg->angle[i];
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

  bool HandleMove(letbe::Move_once::Request& req,
                  letbe::Move_once::Response& res) {
    InitializeResponse(&res);
    std::unique_lock<std::mutex> execution_lock(execution_mutex_,
                                                 std::try_to_lock);
    if (!execution_lock.owns_lock()) {
      const MotionResult busy = FailedResult(
          MotionErrorCode::kUnsafeState,
          "another move_once request is already executing", 0, ReadState());
      PublishTerminalFailure(req, "request", busy);
      FillResponse(busy, &res);
      return true;
    }

    bool continued_queued_tail = false;
    MotionResult ready = pipeline_start_gate_.ValidateAndConsume(
        ReadState(), ros::WallTime::now().toSec(),
        config_.move_service.feedback_timeout_sec, &continued_queued_tail);
    if (!ready.ok) {
      if (continued_queued_tail) {
        ready = StopAfterSubmittedFailure(std::move(ready));
      }
      PublishTerminalFailure(req, "precheck", ready);
      FillResponse(ready, &res);
      return true;
    }
    request_has_accepted_motion_ = continued_queued_tail;

    PreparedPickPlaceStep step;
    MotionResult preparation = BuildPreparedStep(req, &step);
    if (!preparation.ok) {
      if (request_has_accepted_motion_) {
        preparation = StopAfterSubmittedFailure(std::move(preparation));
      }
      PublishTerminalFailure(req, "prepare", preparation);
      FillResponse(preparation, &res);
      return true;
    }

    MotionCallbacks callbacks;
    callbacks.move_pose =
        [this](const Pose6& pose, bool wait) { return MovePose(pose, wait); };
    callbacks.move_transfer_to_contact = [this, &res](
                                  const std::vector<Joint6>& candidates,
                                  const Pose6& approach_target,
                                  const Pose6& contact_target) {
      const RobotStateSnapshot before = ReadState();
      const ros::WallTime started = ros::WallTime::now();
      if (!planning_client_) {
        const MotionResult unavailable = FailedResult(
            MotionErrorCode::kInvalidTarget,
            "blended planning client is unavailable", 0, before);
        return TransferMotionResult{unavailable, "cartesian_fallback"};
      }
      const auto make_parameters = [this](double radius_mm,
                                          double timeout_sec) {
        BlendedMotionParameters parameters;
        parameters.joint_speed_deg_s =
            config_.transfer_motion.joint_speed_deg_s;
        parameters.joint_acc_deg_s2 =
            config_.transfer_motion.joint_acc_deg_s2;
        parameters.cartesian_speed_mm_s =
            config_.move_service.move_mvvelo;
        parameters.cartesian_acc_mm_s2 = config_.move_service.move_mvacc;
        parameters.first_radius_mm = radius_mm;
        parameters.timeout_sec = timeout_sec;
        parameters.position_tolerance_mm =
            config_.move_service.wait_position_tolerance_mm;
        parameters.prior_motion_queued = request_has_accepted_motion_;
        return parameters;
      };
      const auto cartesian_fallback = [&]() {
        res.transfer_mode = "cartesian_fallback";
        MotionResult result = planning_client_->MoveCartesianToCartesianBlend(
            approach_target, contact_target,
            make_parameters(config_.move_service.move_mvradii,
                            config_.move_service.wait_timeout_sec));
        request_has_accepted_motion_ = false;
        return result;
      };
      if (!JointTransferRequested(config_.transfer_motion.enabled,
                                  candidates.size())) {
        if (!candidates.empty()) {
          ROS_WARN("joint candidates ignored because high joint transfer is disabled");
        }
        const MotionResult fallback = cartesian_fallback();
        return TransferMotionResult{fallback, res.transfer_mode};
      }
      std::string live_state_reason;
      const bool live_state_usable = JointSelectionStateIsUsable(
          before, started.toSec(), config_.move_service.feedback_timeout_sec,
          &live_state_reason);
      if (!live_state_usable) {
        if (!live_state_usable) {
          ROS_WARN_STREAM("joint transfer skipped before motion: "
                          << live_state_reason
                          << "; using Cartesian fallback");
        }
        const MotionResult fallback = cartesian_fallback();
        return TransferMotionResult{fallback, res.transfer_mode};
      }
      const LiveJointSelection selection = SelectLiveJointCandidate(
          before.joints, candidates, config_.transfer_motion);
      MotionResult result;
      bool joint_blend_completed = false;
      bool unsafe_submission_failure = false;
      const double speed_rad_s =
          config_.transfer_motion.joint_speed_deg_s * kPi / 180.0;
      const double acceleration_rad_s2 =
          config_.transfer_motion.joint_acc_deg_s2 * kPi / 180.0;
      for (std::size_t candidate_index = 0;
           candidate_index < selection.ranked_candidates.size();
           ++candidate_index) {
        const Joint6& target = selection.ranked_candidates[candidate_index];
        const PathCheckResult check = planning_client_->CheckJointPath(
            {before.joints, target}, speed_rad_s, acceleration_rad_s2);
        if (!check.ok) {
          ROS_WARN_STREAM(
              "joint transfer candidate rejected before motion: candidate="
              << candidate_index << ", message=" << check.message
              << ", ret=" << check.controller_ret
              << ", failing_index=" << check.failing_index
              << ", only_check_result=" << check.only_check_result);
          if (check.controller_ret == 0) {
            break;
          }
          continue;
        }
        ROS_INFO_STREAM(
            "joint blended transfer selected: candidate=" << candidate_index
            << ", joint_speed_deg_s="
            << config_.transfer_motion.joint_speed_deg_s
            << ", joint_acc_deg_s2="
            << config_.transfer_motion.joint_acc_deg_s2
            << ", blend_radius_mm="
            << config_.transfer_motion.blend_radius_mm);
        const BlendedExecutionResult execution =
            planning_client_->MoveJointToCartesianBlend(
                target, contact_target,
                make_parameters(config_.transfer_motion.blend_radius_mm,
                                config_.transfer_motion.timeout_sec));
        result = execution.motion;
        request_has_accepted_motion_ = false;
        if (result.ok) {
          joint_blend_completed = true;
          res.transfer_mode = "joint_blended";
          break;
        }
        if (!execution.safe_to_fallback) {
          unsafe_submission_failure = true;
          res.transfer_mode = "joint_blended";
          break;
        }
        ROS_WARN_STREAM(
            "move_jointb rejected candidate before acceptance: candidate="
            << candidate_index << ", message=" << result.message
            << "; trying another candidate or Cartesian fallback");
      }
      if (!joint_blend_completed && !unsafe_submission_failure) {
        result = cartesian_fallback();
      }
      const RobotStateSnapshot after = result.final_state.available
                                           ? result.final_state
                                           : ReadState();
      res.transfer_motion_sec = static_cast<float>(
          (ros::WallTime::now() - started).toSec());
      res.transfer_controller_ret =
          static_cast<int16_t>(result.controller_ret);
      if (before.available) {
        res.transfer_start_j6_rad = static_cast<float>(before.joints[5]);
      }
      if (after.available) {
        const double end_j6 = after.joints[5];
        res.transfer_end_j6_rad = static_cast<float>(end_j6);
        res.transfer_max_abs_j6_rad = static_cast<float>(std::max(
            std::abs(static_cast<double>(res.transfer_start_j6_rad)),
            std::abs(end_j6)));
      }
      return TransferMotionResult{result, res.transfer_mode};
    };
    callbacks.set_suction =
        [this](bool enabled) { return SetSuction(enabled); };
    const ros::WallTime step_started = ros::WallTime::now();
    ros::WallTime phase_started;
    double pick_phase_sec = 0.0;
    double transfer_phase_sec = 0.0;
    double place_tail_sec = 0.0;
    callbacks.report_segment =
        [this, &req, &res, &phase_started, &pick_phase_sec,
         &transfer_phase_sec, &place_tail_sec](
            const MotionSegmentEvent& event) {
          if (event.phase == SegmentPhase::kStarted &&
              (event.segment == "pick_approach" ||
               event.segment == "pick_lift" ||
               event.segment == "place_lift")) {
            phase_started = ros::WallTime::now();
          }
          if (event.phase == SegmentPhase::kCompleted) {
            const double elapsed = (ros::WallTime::now() - phase_started).toSec();
            if (event.segment == "suction_on") {
              pick_phase_sec = elapsed;
            } else if (event.segment == "suction_off") {
              transfer_phase_sec = elapsed;
            } else if (event.segment == "place_lift") {
              place_tail_sec = elapsed;
            }
          }
          PublishExecutionStatus(req, event, res.transfer_mode);
        };

    const MotionResult result = ExecutePreparedStep(step, callbacks);
    if (result.ok && !step.wait_for_place_lift) {
      pipeline_start_gate_.AuthorizeQueuedTail();
    }
    FillResponse(result, &res);
    ROS_INFO_STREAM(
        "motion pipeline timing: step=" << req.step_index
        << ", policy="
        << (config_.move_service.pipelined_execution_enabled ? "pipelined"
                                                              : "strict")
        << ", total=" << (ros::WallTime::now() - step_started).toSec()
        << "s, pick_phase=" << pick_phase_sec
        << "s, transfer_phase=" << transfer_phase_sec
        << "s, place_tail=" << place_tail_sec
        << "s, pick_lift_wait="
        << (step.wait_for_pick_lift ? "true" : "false")
        << ", place_lift_wait="
        << (step.wait_for_place_lift ? "true" : "false"));
    if (!result.ok) {
      ROS_ERROR_STREAM("move_once failed: " << res.message);
    }
    return true;
  }

  MotionResult BuildPreparedStep(const letbe::Move_once::Request& req,
                                 PreparedPickPlaceStep* step) const {
    if (step == nullptr) {
      return FailedResult(MotionErrorCode::kInvalidTarget,
                          "prepared step output is null", 0, ReadState());
    }
    if (req.transfer_joint_candidates.size() % 6 != 0) {
      return FailedResult(MotionErrorCode::kInvalidTarget,
                          "joint transfer candidates must contain groups of six",
                          0, ReadState());
    }

    const double place_yaw = GuardPlaceYaw(req.angle);

    step->step_index = req.step_index;
    step->poses = BuildPickPlaceWaypoints(
        config_.move_service, cv::Point2d(req.x1, req.y1),
        cv::Point2d(req.x2, req.y2), req.pick_angle, place_yaw);
    for (std::size_t offset = 0;
         offset < req.transfer_joint_candidates.size(); offset += 6) {
      Joint6 candidate{};
      for (std::size_t i = 0; i < candidate.size(); ++i) {
        candidate[i] = req.transfer_joint_candidates[offset + i];
      }
      step->transfer_joint_candidates.push_back(candidate);
    }
    for (const Pose6& pose : step->poses) {
      if (!PoseIsFinite(pose)) {
        return FailedResult(MotionErrorCode::kInvalidTarget,
                            "prepared Cartesian pose is not finite", 0,
                            ReadState());
      }
    }
    for (const Joint6& candidate : step->transfer_joint_candidates) {
      if (!PoseIsFinite(candidate)) {
        return FailedResult(MotionErrorCode::kInvalidTarget,
                            "prepared joint candidate is not finite", 0,
                            ReadState());
      }
    }
    const bool joint_transfer_may_run =
        config_.transfer_motion.enabled &&
        !step->transfer_joint_candidates.empty();
    step->wait_for_pick_lift =
        !config_.move_service.pipelined_execution_enabled ||
        joint_transfer_may_run;
    step->wait_for_place_lift =
        !config_.move_service.pipelined_execution_enabled ||
        !req.continue_pipeline;
    return SuccessfulResult(ReadState());
  }

  MotionResult MovePose(const Pose6& pose, bool wait) {
    xarm_msgs::Move service;
    service.request.pose.assign(pose.begin(), pose.end());
    service.request.mvacc =
        static_cast<float>(config_.move_service.move_mvacc);
    service.request.mvvelo =
        static_cast<float>(config_.move_service.move_mvvelo);
    service.request.mvtime =
        static_cast<float>(config_.move_service.move_mvtime);
    service.request.mvradii =
        static_cast<float>(config_.move_service.move_mvradii);

    SetDriverWait(false);
    if (!move_lineb_client_.call(service)) {
      return StopAfterSubmittedFailure(FailedResult(
          MotionErrorCode::kTransport,
          "move_lineb transport failure; submission state unknown", 0,
          ReadState()));
    }
    if (service.response.ret != 0) {
      MotionResult rejected = FailedResult(
          MotionErrorCode::kControllerRejected, service.response.message,
          service.response.ret, ReadState());
      return request_has_accepted_motion_
                 ? StopAfterSubmittedFailure(std::move(rejected))
                 : rejected;
    }
    request_has_accepted_motion_ = true;
    if (!wait) {
      return SuccessfulResult(ReadState());
    }
    MotionResult result = WaitForPose(pose, ros::WallTime::now().toSec());
    if (!result.ok) {
      return StopAfterSubmittedFailure(std::move(result));
    }
    request_has_accepted_motion_ = false;
    return result;
  }

  MotionResult StopAfterSubmittedFailure(MotionResult failure) {
    const bool stop_accepted =
        RequestControllerStop("queued Cartesian motion failure");
    failure.message += stop_accepted
                           ? "; controller stop state accepted; suction unchanged"
                           : "; STOP REQUEST FAILED; suction unchanged";
    failure.final_state = ReadState();
    request_has_accepted_motion_ = false;
    return failure;
  }

  bool RequestControllerStop(const std::string& reason) {
    xarm_msgs::SetInt16 service;
    service.request.data = 4;
    if (!set_state_client_.call(service)) {
      ROS_ERROR_STREAM("failed to call controller stop service: "
                       << config_.move_service.set_state_service
                       << ", reason=" << reason);
      return false;
    }
    if (service.response.ret != 0) {
      ROS_ERROR_STREAM("controller rejected stop state: ret="
                       << service.response.ret << ", message="
                       << service.response.message << ", reason=" << reason);
      return false;
    }
    ROS_ERROR_STREAM("controller STOP state accepted; suction remains unchanged; reason="
                     << reason);
    return true;
  }

  MotionResult WaitForPose(const Pose6& pose,
                           double command_accepted_sec) const {
    ArrivalTarget target = ArrivalTarget::Cartesian(pose);
    target.position_tolerance_mm =
        config_.move_service.wait_position_tolerance_mm;

    ArrivalLimits limits;
    limits.deadline_sec =
        command_accepted_sec + config_.move_service.wait_timeout_sec;
    limits.feedback_timeout_sec = config_.move_service.feedback_timeout_sec;
    limits.feedback_after_sec = command_accepted_sec;
    limits.stable_samples = 3;
    ArrivalMonitor monitor(target, limits);

    while (ros::ok()) {
      const double now_sec = ros::WallTime::now().toSec();
      const ArrivalObservation observation =
          monitor.Observe(ReadState(), now_sec);
      if (observation.state == WaitState::kArrived ||
          observation.state == WaitState::kFailed) {
        return observation.result;
      }
      ros::WallDuration(0.01).sleep();
    }
    return FailedResult(MotionErrorCode::kUnsafeState,
                        "ROS stopped while waiting for motion", 0,
                        ReadState());
  }

  MotionResult SetSuction(bool enabled) {
    if (!enabled &&
        config_.move_service.place_release_above_enabled &&
        config_.move_service.place_release_above_dwell_sec > 0.0) {
      ros::WallDuration(
          config_.move_service.place_release_above_dwell_sec).sleep();
    }
    if (!config_.move_service.suction_enabled) {
      return SuccessfulResult(ReadState());
    }
    if (!enabled && config_.move_service.suction_off_delay_sec > 0.0) {
      ros::WallDuration(config_.move_service.suction_off_delay_sec).sleep();
    }

    xarm_msgs::SetDigitalIO service;
    service.request.io_num = config_.move_service.suction_io_num;
    service.request.value = enabled ? 1 : 0;
    if (!suction_client_.call(service)) {
      return FailedResult(MotionErrorCode::kTransport,
                          "failed to call suction service", 0, ReadState());
    }
    if (service.response.ret != 0) {
      return FailedResult(MotionErrorCode::kControllerRejected,
                          service.response.message, service.response.ret,
                          ReadState());
    }

    const double delay =
        enabled ? config_.move_service.suction_on_delay_sec +
                      config_.move_service.suction_settle_sec
                : config_.move_service.release_settle_sec;
    if (delay > 0.0) {
      ros::WallDuration(delay).sleep();
    }
    return SuccessfulResult(ReadState());
  }

  bool CallGoHome() {
    xarm_msgs::Move service;
    service.request.mvvelo =
        static_cast<float>(config_.move_service.go_home_mvvelo);
    service.request.mvacc =
        static_cast<float>(config_.move_service.go_home_mvacc);
    service.request.mvtime =
        static_cast<float>(config_.move_service.go_home_mvtime);
    if (!go_home_client_.call(service)) {
      ROS_ERROR("failed to call go_home service");
      return false;
    }
    if (service.response.ret != 0) {
      ROS_ERROR_STREAM("go_home rejected: ret=" << service.response.ret
                                                 << ", message="
                                                 << service.response.message);
      return false;
    }
    return true;
  }

  double GuardPlaceYaw(double yaw) const {
    if (!config_.move_service.place_yaw_pi_guard_enabled) {
      return yaw;
    }
    if (std::abs(std::abs(yaw) - kPi) <=
        config_.move_service.place_yaw_pi_guard_threshold_rad) {
      return config_.move_service.place_yaw_pi_guard_replacement_rad;
    }
    return yaw;
  }

  void PublishExecutionStatus(const letbe::Move_once::Request& req,
                              const MotionSegmentEvent& event,
                              const std::string& transfer_mode) {
    const RobotStateSnapshot state = ReadState();
    letbe::ExecutionStatus status;
    status.header.stamp = ros::Time::now();
    status.source = "move_service_node";
    status.step_index = req.step_index;
    status.segment = event.segment;
    status.carrying = event.carrying;
    status.j6_rad = state.available ? static_cast<float>(state.joints[5]) : 0.0F;
    status.selected_equivalent_deg = req.selected_equivalent_deg;
    status.transfer_mode = transfer_mode;
    status.error_code = event.phase == SegmentPhase::kFailed
                            ? ToString(event.result.code)
                            : "";
    if (event.phase == SegmentPhase::kStarted) {
      status.message = "started";
    } else if (event.phase == SegmentPhase::kCompleted) {
      status.message = "completed";
    } else {
      status.message = event.result.message;
    }
    execution_status_pub_.publish(status);
  }

  void PublishTerminalFailure(const letbe::Move_once::Request& req,
                              const std::string& segment,
                              const MotionResult& result) {
    MotionSegmentEvent event;
    event.segment = segment;
    event.phase = SegmentPhase::kFailed;
    event.carrying = false;
    event.result = result;
    PublishExecutionStatus(req, event, "cartesian_fallback");
  }

  void InitializeResponse(letbe::Move_once::Response* res) const {
    res->result = false;
    res->error_code = ToString(MotionErrorCode::kUnsafeState);
    res->message = "move_once did not complete";
    res->transfer_mode = "cartesian_fallback";
    res->final_j6_rad = 0.0F;
    res->transfer_motion_sec = 0.0F;
    res->transfer_start_j6_rad = 0.0F;
    res->transfer_end_j6_rad = 0.0F;
    res->transfer_max_abs_j6_rad = 0.0F;
    res->transfer_controller_ret = 0;
  }

  void FillResponse(const MotionResult& result,
                    letbe::Move_once::Response* res) const {
    const RobotStateSnapshot state = result.final_state.available
                                         ? result.final_state
                                         : ReadState();
    res->result = result.ok;
    res->error_code = ToString(result.code);
    res->final_j6_rad =
        state.available ? static_cast<float>(state.joints[5]) : 0.0F;

    std::ostringstream message;
    message << result.message << ", controller_ret=" << result.controller_ret
            << ", robot_state=" << state.state
            << ", robot_error=" << state.error;
    res->message = message.str();
  }

  void SetDriverWait(bool enabled) {
    nh_.setParam(config_.move_service.wait_for_finish_param, enabled);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber pose_sub_;
  ros::Publisher execution_status_pub_;
  ros::ServiceServer service_;
  ros::ServiceClient move_lineb_client_;
  ros::ServiceClient move_joint_blended_client_;
  ros::ServiceClient check_joint_path_client_;
  ros::ServiceClient set_state_client_;
  ros::ServiceClient go_home_client_;
  ros::ServiceClient suction_client_;

  AppConfig config_;
  mutable std::mutex state_mutex_;
  RobotStateSnapshot state_;
  std::mutex execution_mutex_;
  PipelineStartGate pipeline_start_gate_;
  bool request_has_accepted_motion_ = false;
  std::unique_ptr<XarmPlanningClient> planning_client_;
};

}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "move_service_node");
  letbe::MoveServiceNode node;
  if (!node.Init()) {
    return 1;
  }
  ros::MultiThreadedSpinner spinner(2);
  spinner.spin();
  return 0;
}
