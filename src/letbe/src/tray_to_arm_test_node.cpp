#include <string>
#include <vector>

#include <ros/ros.h>
#include <xarm_msgs/Move.h>

#include "letbe/runtime_config.h"

namespace letbe {

class TrayToArmTestNode {
 public:
  TrayToArmTestNode() : nh_(), pnh_("~") {}

  bool Init() {
    std::string error;
    if (!LoadConfig(pnh_, &config_, &error)) {
      ROS_ERROR_STREAM("failed to load config: " << error);
      return false;
    }
    pnh_.param("board_x", board_x_, board_x_);
    pnh_.param("board_y", board_y_, board_y_);
    pnh_.param("move_enable", move_enable_, move_enable_);
    pnh_.param("move_to_standby", move_to_standby_, move_to_standby_);
    pnh_.param("descend", descend_, descend_);
    pnh_.param("fixed_z_mm", fixed_z_mm_, fixed_z_mm_);
    pnh_.param("mvacc", move_mvacc_, config_.move_service.move_mvacc);
    pnh_.param("mvvelo", move_mvvelo_, config_.move_service.move_mvvelo);
    pnh_.param("mvtime", move_mvtime_, config_.move_service.move_mvtime);
    pnh_.param("mvradii", move_mvradii_, 0.0);

    move_client_ =
        nh_.serviceClient<xarm_msgs::Move>(config_.move_service.move_line_service);
    return true;
  }

  int Run() {
    if (move_enable_ && move_to_standby_) {
      SetWaitForFinish(true);
      ROS_INFO_STREAM("moving to standby_pose before tray verification");
      if (!CallMove(config_.execution.standby_pose)) {
        ROS_ERROR("failed to move to standby_pose");
        return 1;
      }
    }

    const cv::Point2d xy =
        ApplyPlanarTransform(config_.calibration.place_transform, board_x_, board_y_);
    if (!IsFinitePoint(xy)) {
      ROS_ERROR_STREAM("place_transform produced invalid point for board=(" << board_x_
                                                                            << "," << board_y_
                                                                            << ")");
      return 1;
    }
    const double z = fixed_z_mm_ > -10000.0
                         ? fixed_z_mm_
                         : EvaluateHeightModel(config_.move_service.place_z_model,
                                               xy.x, xy.y);
    ROS_INFO_STREAM("board=(" << board_x_ << "," << board_y_ << ") -> robot_place=("
                              << xy.x << "," << xy.y << "," << z << ")"
                              << ", mvvelo=" << move_mvvelo_
                              << ", mvacc=" << move_mvacc_);

    if (move_enable_) {
      MoveTo(xy.x, xy.y, z);
    }
    return 0;
  }

 private:
  bool CallMove(const std::vector<float>& pose) {
    xarm_msgs::Move service;
    service.request.pose = pose;
    service.request.mvacc = static_cast<float>(move_mvacc_);
    service.request.mvvelo = static_cast<float>(move_mvvelo_);
    service.request.mvtime = static_cast<float>(move_mvtime_);
    service.request.mvradii = static_cast<float>(move_mvradii_);
    if (!move_client_.call(service)) {
      ROS_ERROR_STREAM("failed to call " << config_.move_service.move_line_service);
      return false;
    }
    if (service.response.ret != 0) {
      ROS_ERROR_STREAM("move_line returned ret=" << service.response.ret
                                                 << " message=" << service.response.message);
      return false;
    }
    return true;
  }

  void SetWaitForFinish(bool enabled) {
    nh_.setParam(config_.move_service.wait_for_finish_param, enabled);
  }

  void MoveTo(double x, double y, double z) {
    SetWaitForFinish(true);
    const float yaw = static_cast<float>(config_.move_service.pick_yaw_rad);
    const float approach_z =
        static_cast<float>(z + config_.move_service.approach_height_delta_mm);
    const std::vector<float> approach = {
        static_cast<float>(x), static_cast<float>(y), approach_z,
        static_cast<float>(config_.move_service.place_roll_rad),
        static_cast<float>(config_.move_service.place_pitch_rad), yaw};
    if (!CallMove(approach) || !descend_) {
      return;
    }
    const std::vector<float> target = {
        static_cast<float>(x), static_cast<float>(y), static_cast<float>(z),
        static_cast<float>(config_.move_service.place_roll_rad),
        static_cast<float>(config_.move_service.place_pitch_rad), yaw};
    CallMove(target);
    CallMove(approach);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::ServiceClient move_client_;
  AppConfig config_;
  double board_x_ = 0.0;
  double board_y_ = 0.0;
  bool move_enable_ = false;
  bool move_to_standby_ = true;
  bool descend_ = false;
  double fixed_z_mm_ = -99999.0;
  double move_mvacc_ = 500.0;
  double move_mvvelo_ = 200.0;
  double move_mvtime_ = 0.0;
  double move_mvradii_ = 0.0;
};

}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "tray_to_arm_test_node");
  letbe::TrayToArmTestNode node;
  if (!node.Init()) {
    return 1;
  }
  return node.Run();
}
