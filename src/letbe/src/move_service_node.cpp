#include <algorithm>
#include <cmath>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

#include <ros/ros.h>
#include <std_msgs/Float32.h>
#include <xarm_msgs/Move.h>
#include <xarm_msgs/RobotMsg.h>
#include <xarm_msgs/SetDigitalIO.h>

#include "letbe/Move_once.h"
#include "letbe/runtime_config.h"

namespace letbe {

namespace {

double SecondsSince(const ros::WallTime& start) {
  return (ros::WallTime::now() - start).toSec();
}

std::string FormatSeconds(double seconds) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << seconds << "s";
  return oss.str();
}

double NormalizeAngle(double angle_rad) {
  while (angle_rad > M_PI) {
    angle_rad -= 2.0 * M_PI;
  }
  while (angle_rad <= -M_PI) {
    angle_rad += 2.0 * M_PI;
  }
  return angle_rad;
}

double ShortestAngleDelta(double from_rad, double to_rad) {
  return NormalizeAngle(to_rad - from_rad);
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
    ROS_INFO_STREAM("reference-style executor ready: service="
                    << config_.move_service.move_once_service
                    << ", move_lineb=" << config_.move_service.move_lineb_service
                    << ", suction_io=" << config_.move_service.suction_io_num
                    << ", mvvelo=" << config_.move_service.move_mvvelo
                    << ", mvacc=" << config_.move_service.move_mvacc
                    << ", mvradii=" << config_.move_service.move_mvradii
                    << ", arrival_tolerance="
                    << config_.move_service.wait_position_tolerance_mm);
    ROS_INFO_STREAM("suction control is "
                    << (config_.move_service.suction_enabled ? "enabled" : "disabled"));

    pose_sub_ = nh_.subscribe(config_.move_service.pose_topic, 10,
                              &MoveServiceNode::PoseCallback, this);
    move_lineb_client_ =
        nh_.serviceClient<xarm_msgs::Move>(config_.move_service.move_lineb_service);
    go_home_client_ =
        nh_.serviceClient<xarm_msgs::Move>(config_.move_service.go_home_service);
    suction_client_ =
        nh_.serviceClient<xarm_msgs::SetDigitalIO>(config_.move_service.suction_service);
    sleep_pub_ =
        nh_.advertise<std_msgs::Float32>(config_.move_service.sleep_topic, 1);
    service_ = nh_.advertiseService(config_.move_service.move_once_service,
                                    &MoveServiceNode::HandleMove, this);

    if (config_.move_service.go_home_on_start) {
      if (!CallGoHome("on start")) {
        return false;
      }
    }
    return true;
  }

 private:
  void PoseCallback(const xarm_msgs::RobotMsg::ConstPtr& msg) {
    if (msg->pose.size() < 6) {
      return;
    }
    std::lock_guard<std::mutex> lock(pose_mutex_);
    current_pose_.assign(msg->pose.begin(), msg->pose.end());
    have_pose_ = true;
    if (msg->angle.size() >= 6) {
      current_j6_angle_rad_ = msg->angle[5];
      have_j6_angle_ = true;
    }
    last_state_wall_time_ = ros::WallTime::now();
  }

  bool CheckMovingLikeReference(const std::vector<float>& target_pose) {
    std::vector<float> pose;
    bool have_pose = false;
    {
      std::lock_guard<std::mutex> lock(pose_mutex_);
      pose = current_pose_;
      have_pose = have_pose_;
    }
    if (!have_pose || pose.size() < 3 || target_pose.size() < 3) {
      return true;
    }

    const double distance =
        std::fabs(target_pose[0] - pose[0]) +
        std::fabs(target_pose[1] - pose[1]) +
        std::fabs(target_pose[2] - pose[2]);
    usleep(10000);
    return distance > config_.move_service.wait_position_tolerance_mm;
  }

  bool HandleMove(letbe::Move_once::Request& req,
                  letbe::Move_once::Response& res) {
    // This intentionally mirrors learning_xarm/src/move_service.cpp:
    // queue move_lineb segments with wait_for_finish=false, wait only at the real
    // pick/place TCP XYZ, and do not turn controller ret/err feedback into a
    // mid-run service failure. This is the production executor; strict checking
    // belongs in separate debug tools.
    res.result = false;

    const float pick_z = static_cast<float>(
        EvaluateHeightModel(config_.move_service.pick_z_model, req.x1, req.y1));
    const float place_z = static_cast<float>(
        EvaluateHeightModel(config_.move_service.place_z_model, req.x2, req.y2));
    float pick_yaw = req.pick_angle;
    float place_yaw = GuardPlaceYaw(req.angle);
    J6GuardDecision j6_guard =
        ApplyJ6Guard(req.pick_angle, place_yaw, &pick_yaw);
    if (!j6_guard.allowed) {
      ROS_ERROR_STREAM("move_once rejected by J6 guard before queuing motion: "
                       << j6_guard.reason
                       << ". Run the main planner from the beginning so it can "
                          "go_home before vision and unwind J6.");
      return true;
    }
    double place_yaw_guard_offset = 0.0;
    if (j6_guard.reset_pick_yaw) {
      place_yaw_guard_offset = ShortestAngleDelta(req.pick_angle, pick_yaw);
      place_yaw = GuardPlaceYaw(static_cast<float>(
          NormalizeAngle(req.angle + place_yaw_guard_offset)));
    }
    const float pick_up_z = static_cast<float>(config_.move_service.up_height_mm);
    const float approach_z = static_cast<float>(
        config_.move_service.up_height_mm +
        config_.move_service.approach_height_delta_mm);
    const bool release_above_enabled =
        config_.move_service.place_release_above_enabled;
    const float place_release_z = static_cast<float>(
        release_above_enabled
            ? place_z + config_.move_service.place_release_above_delta_mm
            : place_z);

    const std::vector<float> pick_approach = {
        req.x1, req.y1, approach_z,
        static_cast<float>(config_.move_service.pick_roll_rad),
        static_cast<float>(config_.move_service.pick_pitch_rad),
        pick_yaw};
    const std::vector<float> pick_pose = {
        req.x1, req.y1, pick_z,
        static_cast<float>(config_.move_service.pick_roll_rad),
        static_cast<float>(config_.move_service.pick_pitch_rad),
        pick_yaw};
    const std::vector<float> pick_lift = {
        req.x1, req.y1, pick_up_z,
        static_cast<float>(config_.move_service.pick_roll_rad),
        static_cast<float>(config_.move_service.pick_pitch_rad),
        pick_yaw};
    const std::vector<float> place_approach = {
        req.x2, req.y2, approach_z,
        static_cast<float>(config_.move_service.place_roll_rad),
        static_cast<float>(config_.move_service.place_pitch_rad), place_yaw};
    const std::vector<float> place_release_pose = {
        req.x2, req.y2, place_release_z,
        static_cast<float>(config_.move_service.place_roll_rad),
        static_cast<float>(config_.move_service.place_pitch_rad), place_yaw};
    const std::vector<float> place_lift = {
        req.x2, req.y2, pick_up_z,
        static_cast<float>(config_.move_service.place_roll_rad),
        static_cast<float>(config_.move_service.place_pitch_rad), place_yaw};

    ROS_INFO_STREAM("move_once reference target: pick=(" << req.x1 << ","
                    << req.y1 << "," << pick_z << "), place=(" << req.x2
                    << "," << req.y2 << "," << place_z
                    << "), place_release_z=" << place_release_z
                    << ", release_above="
                    << (release_above_enabled ? "true" : "false")
                    << ", yaw_raw="
                    << req.angle << ", pick_yaw=" << pick_yaw
                    << ", place_yaw_used=" << place_yaw
                    << ", place_yaw_guard_offset=" << place_yaw_guard_offset
                    << ", j6=" << (j6_guard.have_feedback ? j6_guard.j6_angle_rad : 999.0)
                    << ", j6_reset="
                    << (j6_guard.reset_pick_yaw ? "true" : "false"));

    const ros::WallTime total_start = ros::WallTime::now();

    const ros::WallTime pick_start = ros::WallTime::now();
    SetWaitForFinish(false);
    PublishSleep(config_.move_service.motion_queue_sleep_sec);

    CallMoveLineB(pick_approach);
    CallMoveLineB(pick_pose);
    while (ros::ok() && CheckMovingLikeReference(pick_pose)) {
    }
    const double pick_to_contact_sec = SecondsSince(pick_start);

    const ros::WallTime suction_start = ros::WallTime::now();
    SetWaitForFinish(true);
    if (config_.move_service.suction_enabled) {
      SetSuction(true);
      ros::Duration(config_.move_service.suction_on_delay_sec).sleep();
      ros::Duration(config_.move_service.suction_settle_sec).sleep();
    }
    const double suction_wait_sec = SecondsSince(suction_start);

    const ros::WallTime transfer_start = ros::WallTime::now();
    SetWaitForFinish(false);
    PublishSleep(config_.move_service.motion_queue_sleep_sec);

    CallMoveLineB(pick_lift);
    CallMoveLineB(place_approach);
    CallMoveLineB(place_release_pose);
    while (ros::ok() && CheckMovingLikeReference(place_release_pose)) {
    }
    const double transfer_to_place_sec = SecondsSince(transfer_start);

    const ros::WallTime release_start = ros::WallTime::now();
    SetWaitForFinish(true);
    if (release_above_enabled &&
        config_.move_service.place_release_above_dwell_sec > 0.0) {
      ros::Duration(config_.move_service.place_release_above_dwell_sec).sleep();
    }
    if (config_.move_service.suction_enabled) {
      ros::Duration(config_.move_service.suction_off_delay_sec).sleep();
      SetSuction(false);
      ros::Duration(config_.move_service.release_settle_sec).sleep();
    }
    const double release_wait_sec = SecondsSince(release_start);

    const ros::WallTime lift_queue_start = ros::WallTime::now();
    CallMoveLineB(place_lift);
    SetWaitForFinish(true);
    const double place_lift_queue_sec = SecondsSince(lift_queue_start);

    const double total_sec = SecondsSince(total_start);
    const double configured_wait_sec =
        config_.move_service.suction_on_delay_sec +
        config_.move_service.suction_settle_sec +
        (release_above_enabled
             ? config_.move_service.place_release_above_dwell_sec
             : 0.0) +
        config_.move_service.suction_off_delay_sec +
        config_.move_service.release_settle_sec;
    const double effective_configured_wait_sec =
        (config_.move_service.suction_enabled
             ? configured_wait_sec
             : (release_above_enabled
                    ? config_.move_service.place_release_above_dwell_sec
                    : 0.0));
    ROS_INFO_STREAM("move_once timing: total=" << FormatSeconds(total_sec)
                    << ", pick_to_contact="
                    << FormatSeconds(pick_to_contact_sec)
                    << ", suction_wait=" << FormatSeconds(suction_wait_sec)
                    << ", transfer_to_place="
                    << FormatSeconds(transfer_to_place_sec)
                    << ", release_wait=" << FormatSeconds(release_wait_sec)
                    << ", place_lift_queue="
                    << FormatSeconds(place_lift_queue_sec)
                    << ", configured_io_wait="
                    << FormatSeconds(effective_configured_wait_sec)
                    << ", suction_enabled="
                    << (config_.move_service.suction_enabled ? "true" : "false")
                    << ", pick=(" << req.x1 << "," << req.y1 << ","
                    << pick_z << "), place=(" << req.x2 << "," << req.y2
                    << "," << place_z << "), place_release_z="
                    << place_release_z << ", release_above="
                    << (release_above_enabled ? "true" : "false")
                    << ", pick_yaw=" << pick_yaw
                    << ", place_yaw_used=" << place_yaw
                    << ", place_yaw_guard_offset=" << place_yaw_guard_offset
                    << ", j6_reset="
                    << (j6_guard.reset_pick_yaw ? "true" : "false"));

    res.result = true;
    return true;
  }

  float GuardPlaceYaw(float yaw) const {
    if (!config_.move_service.place_yaw_pi_guard_enabled) {
      return yaw;
    }
    const double distance_to_pi = std::fabs(std::fabs(yaw) - M_PI);
    if (distance_to_pi <=
        config_.move_service.place_yaw_pi_guard_threshold_rad) {
      return static_cast<float>(
          config_.move_service.place_yaw_pi_guard_replacement_rad);
    }
    return yaw;
  }

  struct J6Feedback {
    bool available = false;
    double angle_rad = 0.0;
    double age_sec = 0.0;
    double tcp_yaw_rad = 0.0;
  };

  struct J6GuardDecision {
    bool allowed = true;
    bool have_feedback = false;
    bool reset_pick_yaw = false;
    double j6_angle_rad = 0.0;
    std::string reason;
  };

  J6Feedback ReadJ6Feedback() {
    J6Feedback feedback;
    std::lock_guard<std::mutex> lock(pose_mutex_);
    if (!have_j6_angle_ || !have_pose_ || current_pose_.size() < 6) {
      return feedback;
    }
    feedback.available = true;
    feedback.angle_rad = current_j6_angle_rad_;
    feedback.tcp_yaw_rad = current_pose_[5];
    feedback.age_sec = (ros::WallTime::now() - last_state_wall_time_).toSec();
    return feedback;
  }

  bool PlannedYawMayMoveJ6TowardLimit(const J6Feedback& feedback,
                                      double planned_pick_yaw,
                                      double planned_place_yaw) {
    const double sign = feedback.angle_rad >= 0.0 ? 1.0 : -1.0;
    const double delta_to_pick =
        ShortestAngleDelta(feedback.tcp_yaw_rad, planned_pick_yaw);
    const double delta_to_place =
        ShortestAngleDelta(planned_pick_yaw, planned_place_yaw);
    const double first_segment_toward_limit = sign * delta_to_pick;
    const double second_segment_toward_limit = sign * (delta_to_pick + delta_to_place);
    const double worst_toward_limit =
        std::max(0.0, std::max(first_segment_toward_limit,
                               second_segment_toward_limit));
    return std::abs(feedback.angle_rad) + worst_toward_limit >=
           config_.yaw_continuity.j6_reset_threshold_rad;
  }

  J6GuardDecision ApplyJ6Guard(double planned_pick_yaw,
                               double planned_place_yaw,
                               float* guarded_pick_yaw) {
    J6GuardDecision decision;
    if (guarded_pick_yaw == nullptr ||
        !config_.yaw_continuity.enabled ||
        !config_.yaw_continuity.j6_guard_enabled) {
      return decision;
    }

    const J6Feedback feedback = ReadJ6Feedback();
    if (!feedback.available) {
      decision.allowed = !config_.yaw_continuity.j6_feedback_required;
      decision.reason = "missing /xarm/xarm_states.angle[5] feedback";
      if (!decision.allowed) {
        return decision;
      }
      ROS_WARN_STREAM("J6 guard skipped: " << decision.reason);
      return decision;
    }

    decision.have_feedback = true;
    decision.j6_angle_rad = feedback.angle_rad;
    const double max_age = config_.yaw_continuity.j6_feedback_max_age_sec;
    if (max_age > 0.0 && feedback.age_sec > max_age) {
      decision.allowed = !config_.yaw_continuity.j6_feedback_required;
      std::ostringstream oss;
      oss << "stale J6 feedback age=" << feedback.age_sec
          << "s > " << max_age << "s";
      decision.reason = oss.str();
      if (!decision.allowed) {
        return decision;
      }
      ROS_WARN_STREAM("J6 guard skipped: " << decision.reason);
      return decision;
    }

    const double abs_j6 = std::abs(feedback.angle_rad);
    if (config_.yaw_continuity.j6_abort_threshold_rad > 0.0 &&
        abs_j6 >= config_.yaw_continuity.j6_abort_threshold_rad) {
      decision.allowed = false;
      std::ostringstream oss;
      oss << "abs(J6)=" << abs_j6
          << " >= abort_threshold="
          << config_.yaw_continuity.j6_abort_threshold_rad;
      decision.reason = oss.str();
      return decision;
    }

    const bool reset_by_current_angle =
        config_.yaw_continuity.j6_reset_threshold_rad > 0.0 &&
        abs_j6 >= config_.yaw_continuity.j6_reset_threshold_rad;
    const bool reset_by_predicted_motion =
        config_.yaw_continuity.j6_reset_threshold_rad > 0.0 &&
        PlannedYawMayMoveJ6TowardLimit(feedback, planned_pick_yaw,
                                       planned_place_yaw);
    if (reset_by_current_angle || reset_by_predicted_motion) {
      *guarded_pick_yaw =
          static_cast<float>(config_.yaw_continuity.j6_neutral_pick_yaw_rad);
      decision.reset_pick_yaw = true;
      std::ostringstream oss;
      oss << "J6 guard forcing pick_yaw to "
          << config_.yaw_continuity.j6_neutral_pick_yaw_rad
          << " rad, j6=" << feedback.angle_rad
          << ", tcp_yaw=" << feedback.tcp_yaw_rad
          << ", planned_pick_yaw=" << planned_pick_yaw
          << ", planned_place_yaw=" << planned_place_yaw
          << ", reset_by_current="
          << (reset_by_current_angle ? "true" : "false")
          << ", reset_by_prediction="
          << (reset_by_predicted_motion ? "true" : "false");
      decision.reason = oss.str();
      ROS_WARN_STREAM(decision.reason);
    }
    return decision;
  }

  void CallMoveLineB(const std::vector<float>& pose) {
    xarm_msgs::Move service;
    service.request.pose = pose;
    service.request.mvacc = static_cast<float>(config_.move_service.move_mvacc);
    service.request.mvvelo = static_cast<float>(config_.move_service.move_mvvelo);
    service.request.mvtime = static_cast<float>(config_.move_service.move_mvtime);
    service.request.mvradii = static_cast<float>(config_.move_service.move_mvradii);
    if (!move_lineb_client_.call(service)) {
      ROS_WARN("reference executor failed to call move_lineb");
    }
  }

  void SetSuction(bool enabled) {
    xarm_msgs::SetDigitalIO service;
    service.request.io_num = config_.move_service.suction_io_num;
    service.request.value = enabled ? 1 : 0;
    if (!suction_client_.call(service)) {
      ROS_WARN("reference executor failed to call suction service");
    }
  }

  void PublishSleep(double seconds) {
    std_msgs::Float32 message;
    message.data = static_cast<float>(seconds);
    sleep_pub_.publish(message);
  }

  void SetWaitForFinish(bool enabled) {
    nh_.setParam(config_.move_service.wait_for_finish_param, enabled);
  }

  bool CallGoHome(const std::string& reason) {
    xarm_msgs::Move service;
    service.request.mvvelo = static_cast<float>(config_.move_service.go_home_mvvelo);
    service.request.mvacc = static_cast<float>(config_.move_service.go_home_mvacc);
    service.request.mvtime = static_cast<float>(config_.move_service.go_home_mvtime);
    SetWaitForFinish(true);
    ROS_WARN_STREAM("calling go_home " << reason << ": "
                                       << config_.move_service.go_home_service);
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

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber pose_sub_;
  ros::Publisher sleep_pub_;
  ros::ServiceServer service_;
  ros::ServiceClient move_lineb_client_;
  ros::ServiceClient go_home_client_;
  ros::ServiceClient suction_client_;

  AppConfig config_;
  std::mutex pose_mutex_;
  std::vector<float> current_pose_;
  double current_j6_angle_rad_ = 0.0;
  ros::WallTime last_state_wall_time_;
  bool have_pose_ = false;
  bool have_j6_angle_ = false;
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
