#include <array>
#include <cmath>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <xarm_msgs/Move.h>
#include <xarm_msgs/RobotMsg.h>
#include <xarm_msgs/SetDigitalIO.h>

#include "letbe/ExecutionStatus.h"
#include "letbe/Move_once.h"
#include "letbe/arrival_monitor.h"
#include "letbe/motion_sequence.h"
#include "letbe/runtime_config.h"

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
    go_home_client_ = nh_.serviceClient<xarm_msgs::Move>(
        config_.move_service.go_home_service);
    suction_client_ = nh_.serviceClient<xarm_msgs::SetDigitalIO>(
        config_.move_service.suction_service);
    execution_status_pub_ =
        nh_.advertise<letbe::ExecutionStatus>("/letbe/execution_status", 10,
                                              true);
    service_ = nh_.advertiseService(config_.move_service.move_once_service,
                                    &MoveServiceNode::HandleMove, this);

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
                    << config_.move_service.wait_timeout_sec << "s");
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
    InitializeResponse(req, &res);
    std::unique_lock<std::mutex> execution_lock(execution_mutex_,
                                                 std::try_to_lock);
    if (!execution_lock.owns_lock()) {
      const MotionResult busy = FailedResult(
          MotionErrorCode::kUnsafeState,
          "another move_once request is already executing", 0, ReadState());
      PublishTerminalFailure(req, "request", busy);
      FillResponse(req, busy, &res);
      return true;
    }

    const MotionResult ready = ValidateReadyToStart();
    if (!ready.ok) {
      PublishTerminalFailure(req, "precheck", ready);
      FillResponse(req, ready, &res);
      return true;
    }

    PreparedPickPlaceStep step;
    MotionResult preparation = BuildPreparedStep(req, &step);
    if (!preparation.ok) {
      PublishTerminalFailure(req, "prepare", preparation);
      FillResponse(req, preparation, &res);
      return true;
    }

    MotionCallbacks callbacks;
    callbacks.move_pose =
        [this](const Pose6& pose, bool wait) { return MovePose(pose, wait); };
    callbacks.move_joint = [this](const Joint6&) {
      return FailedResult(MotionErrorCode::kInvalidTarget,
                          "joint transfer is not enabled in this executor yet",
                          0, ReadState());
    };
    callbacks.set_suction =
        [this](bool enabled) { return SetSuction(enabled); };
    callbacks.report_segment =
        [this, &req](const MotionSegmentEvent& event) {
          PublishExecutionStatus(req, event);
        };

    const MotionResult result = ExecutePreparedStep(step, callbacks);
    FillResponse(req, result, &res);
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
    if (req.use_joint_transfer && req.transfer_joints.size() != 6) {
      return FailedResult(MotionErrorCode::kInvalidTarget,
                          "joint transfer requires exactly six joint values",
                          0, ReadState());
    }

    const double pick_z = EvaluateHeightModel(config_.move_service.pick_z_model,
                                              req.x1, req.y1);
    const double place_z = EvaluateHeightModel(
        config_.move_service.place_z_model, req.x2, req.y2);
    const double pick_up_z = config_.move_service.up_height_mm;
    const double approach_z = config_.move_service.up_height_mm +
                              config_.move_service.approach_height_delta_mm;
    const double release_z =
        config_.move_service.place_release_above_enabled
            ? place_z +
                  config_.move_service.place_release_above_delta_mm
            : place_z;
    const double place_yaw = GuardPlaceYaw(req.angle);

    step->step_index = req.step_index;
    step->use_joint_transfer = req.use_joint_transfer;
    step->poses = {
        Pose6{req.x1, req.y1, approach_z,
              config_.move_service.pick_roll_rad,
              config_.move_service.pick_pitch_rad, req.pick_angle},
        Pose6{req.x1, req.y1, pick_z, config_.move_service.pick_roll_rad,
              config_.move_service.pick_pitch_rad, req.pick_angle},
        Pose6{req.x1, req.y1, pick_up_z,
              config_.move_service.pick_roll_rad,
              config_.move_service.pick_pitch_rad, req.pick_angle},
        Pose6{req.x2, req.y2, approach_z,
              config_.move_service.place_roll_rad,
              config_.move_service.place_pitch_rad, place_yaw},
        Pose6{req.x2, req.y2, release_z,
              config_.move_service.place_roll_rad,
              config_.move_service.place_pitch_rad, place_yaw},
        Pose6{req.x2, req.y2, pick_up_z,
              config_.move_service.place_roll_rad,
              config_.move_service.place_pitch_rad, place_yaw},
    };
    if (req.use_joint_transfer) {
      for (std::size_t i = 0; i < step->transfer_joints.size(); ++i) {
        step->transfer_joints[i] = req.transfer_joints[i];
      }
    }
    for (const Pose6& pose : step->poses) {
      if (!PoseIsFinite(pose)) {
        return FailedResult(MotionErrorCode::kInvalidTarget,
                            "prepared Cartesian pose is not finite", 0,
                            ReadState());
      }
    }
    if (req.use_joint_transfer && !PoseIsFinite(step->transfer_joints)) {
      return FailedResult(MotionErrorCode::kInvalidTarget,
                          "prepared joint target is not finite", 0,
                          ReadState());
    }
    return SuccessfulResult(ReadState());
  }

  MotionResult ValidateReadyToStart() const {
    const double now_sec = ros::WallTime::now().toSec();
    const RobotStateSnapshot state = ReadState();
    ArrivalTarget target = ArrivalTarget::Cartesian(state.pose);
    ArrivalLimits limits;
    limits.deadline_sec = now_sec + 1.0;
    limits.feedback_timeout_sec = config_.j6_control.feedback_timeout_sec;
    limits.hard_j6_limit_rad =
        config_.j6_control.hard_limit_deg * kPi / 180.0;
    limits.stable_samples = 1;
    ArrivalMonitor monitor(target, limits);
    const ArrivalObservation observation = monitor.Observe(state, now_sec);
    if (observation.state != WaitState::kArrived) {
      return observation.result;
    }
    if (state.state != 2) {
      std::ostringstream message;
      message << "robot is not idle and ready (state=" << state.state << ")";
      return FailedResult(MotionErrorCode::kUnsafeState, message.str(), 0,
                          state);
    }
    return SuccessfulResult(state);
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
      return FailedResult(MotionErrorCode::kTransport,
                          "failed to call move_lineb service", 0,
                          ReadState());
    }
    if (service.response.ret != 0) {
      return FailedResult(MotionErrorCode::kControllerRejected,
                          service.response.message, service.response.ret,
                          ReadState());
    }
    if (!wait) {
      return SuccessfulResult(ReadState());
    }
    return WaitForPose(pose, ros::WallTime::now().toSec());
  }

  MotionResult WaitForPose(const Pose6& pose,
                           double command_accepted_sec) const {
    ArrivalTarget target = ArrivalTarget::Cartesian(pose);
    target.position_tolerance_mm =
        config_.move_service.wait_position_tolerance_mm;

    ArrivalLimits limits;
    limits.deadline_sec =
        command_accepted_sec + config_.move_service.wait_timeout_sec;
    limits.feedback_timeout_sec = config_.j6_control.feedback_timeout_sec;
    limits.feedback_after_sec = command_accepted_sec;
    limits.hard_j6_limit_rad =
        config_.j6_control.hard_limit_deg * kPi / 180.0;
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
                              const MotionSegmentEvent& event) {
    const RobotStateSnapshot state = ReadState();
    letbe::ExecutionStatus status;
    status.header.stamp = ros::Time::now();
    status.source = "move_service_node";
    status.step_index = req.step_index;
    status.segment = event.segment;
    status.carrying = event.carrying;
    status.j6_rad = state.available ? static_cast<float>(state.joints[5]) : 0.0F;
    status.selected_equivalent_deg = req.selected_equivalent_deg;
    status.planned_unwind = req.unwind_performed_before;
    status.unwind_reason = req.unwind_performed_before
                               ? "performed before this step"
                               : "";
    status.transfer_mode =
        req.use_joint_transfer ? "joint_ik" : "cartesian";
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
    PublishExecutionStatus(req, event);
  }

  void InitializeResponse(const letbe::Move_once::Request& req,
                          letbe::Move_once::Response* res) const {
    res->result = false;
    res->error_code = ToString(MotionErrorCode::kUnsafeState);
    res->message = "move_once did not complete";
    res->transfer_mode =
        req.use_joint_transfer ? "joint_ik" : "cartesian";
    res->final_j6_rad = 0.0F;
  }

  void FillResponse(const letbe::Move_once::Request& req,
                    const MotionResult& result,
                    letbe::Move_once::Response* res) const {
    const RobotStateSnapshot state = result.final_state.available
                                         ? result.final_state
                                         : ReadState();
    res->result = result.ok;
    res->error_code = ToString(result.code);
    res->transfer_mode =
        req.use_joint_transfer ? "joint_ik" : "cartesian";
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
  ros::ServiceClient go_home_client_;
  ros::ServiceClient suction_client_;

  AppConfig config_;
  mutable std::mutex state_mutex_;
  RobotStateSnapshot state_;
  std::mutex execution_mutex_;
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
