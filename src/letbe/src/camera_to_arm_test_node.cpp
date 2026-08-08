#include <cmath>
#include <filesystem>
#include <mutex>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <ros/ros.h>
#include <sensor_msgs/image_encodings.h>
#include <xarm_msgs/Move.h>

#include "letbe/runtime_config.h"

namespace letbe {

class CameraToArmTestNode {
 public:
  CameraToArmTestNode() : nh_(), pnh_("~"), image_transport_(nh_) {}

  bool Init() {
    std::string error;
    if (!LoadConfig(pnh_, &config_, &error)) {
      ROS_ERROR_STREAM("failed to load config: " << error);
      return false;
    }
    pnh_.param("move_enable", move_enable_, move_enable_);
    pnh_.param("move_to_standby", move_to_standby_, move_to_standby_);
    pnh_.param("descend", descend_, descend_);
    pnh_.param("fixed_z_mm", fixed_z_mm_, fixed_z_mm_);
    pnh_.param("mvacc", move_mvacc_, config_.move_service.move_mvacc);
    pnh_.param("mvvelo", move_mvvelo_, config_.move_service.move_mvvelo);
    pnh_.param("mvtime", move_mvtime_, config_.move_service.move_mvtime);
    pnh_.param("mvradii", move_mvradii_, 0.0);
    pnh_.param("pixel_u", param_u_, param_u_);
    pnh_.param("pixel_v", param_v_, param_v_);
    pnh_.param("output", output_path_, output_path_);

    move_client_ =
        nh_.serviceClient<xarm_msgs::Move>(config_.move_service.move_line_service);
    pnh_.param("freeze_first_frame", freeze_first_frame_, freeze_first_frame_);

    if (move_enable_ && move_to_standby_) {
      SetWaitForFinish(true);
      ROS_INFO_STREAM("moving to standby_pose before capturing frame");
      if (!CallMove(config_.execution.standby_pose)) {
        ROS_ERROR("failed to move to standby_pose");
        return false;
      }
    }

    image_sub_ = image_transport_.subscribe(
        config_.camera.color_image_topic, 1, &CameraToArmTestNode::ImageCallback, this);

    cv::namedWindow(window_name_, cv::WINDOW_NORMAL);
    cv::setMouseCallback(window_name_, &CameraToArmTestNode::MouseCallback, this);
    ROS_INFO_STREAM("click a pixel in " << window_name_
                                        << "; move_enable=" << move_enable_
                                        << ", move_to_standby=" << move_to_standby_
                                        << ", descend=" << descend_
                                        << ", freeze_first_frame=" << freeze_first_frame_
                                        << ", mvvelo=" << move_mvvelo_
                                        << ", mvacc=" << move_mvacc_);
    return true;
  }

  void Spin() {
    ros::Rate rate(30);
    while (ros::ok()) {
      ros::spinOnce();
      cv::Mat frame;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!latest_frame_.empty()) {
          frame = latest_frame_.clone();
        }
      }

      if (!frame.empty()) {
        if (param_u_ >= 0 && param_v_ >= 0 && !param_click_done_) {
          HandlePixel(param_u_, param_v_, frame);
          param_click_done_ = true;
        }
        cv::imshow(window_name_, frame);
        const int key = cv::waitKey(1);
        if (key == 'r' || key == 'R') {
          std::lock_guard<std::mutex> lock(mutex_);
          frozen_ = false;
          latest_frame_.release();
          ROS_INFO("refresh requested, waiting for next camera frame");
        }
      }
      rate.sleep();
    }
  }

 private:
  static void MouseCallback(int event, int x, int y, int, void* userdata) {
    if (event != cv::EVENT_LBUTTONDOWN || userdata == nullptr) {
      return;
    }
    auto* self = static_cast<CameraToArmTestNode*>(userdata);
    cv::Mat frame;
    {
      std::lock_guard<std::mutex> lock(self->mutex_);
      if (!self->latest_frame_.empty()) {
        frame = self->latest_frame_.clone();
      }
    }
    if (!frame.empty()) {
      self->HandlePixel(x, y, frame);
    }
  }

  void ImageCallback(const sensor_msgs::ImageConstPtr& msg) {
    if (freeze_first_frame_ && frozen_) {
      return;
    }
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception& e) {
      ROS_ERROR_STREAM("cv_bridge conversion failed: " << e.what());
      return;
    }

    cv::Mat frame = cv_ptr->image.clone();
    if (config_.vision.mirror_image) {
      cv::flip(frame, frame, 1);
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_frame_ = frame;
      if (freeze_first_frame_) {
        frozen_ = true;
        ROS_INFO("captured calibration frame; click on this frozen image, press r to refresh");
      }
    }
  }

  void HandlePixel(int u, int v, cv::Mat frame) {
    const cv::Point2d xy =
        ApplyPlanarTransform(config_.calibration.pick_transform, u, v);
    if (!IsFinitePoint(xy)) {
      ROS_ERROR_STREAM("pick_transform produced invalid point for pixel=(" << u << "," << v
                                                                           << ")");
      return;
    }
    const double z = fixed_z_mm_ > -10000.0
                         ? fixed_z_mm_
                         : EvaluateHeightModel(config_.move_service.pick_z_model,
                                               xy.x, xy.y);
    ROS_INFO_STREAM("pixel=(" << u << "," << v << ") -> robot_pick=(" << xy.x << ","
                            << xy.y << "," << z << ")");

    cv::circle(frame, cv::Point(u, v), 8, cv::Scalar(0, 0, 255), 2);
    cv::putText(frame, "robot=(" + std::to_string(static_cast<int>(xy.x)) + "," +
                           std::to_string(static_cast<int>(xy.y)) + ")",
                cv::Point(u + 10, v - 10), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
    SaveMarkedFrame(frame);

    if (move_enable_) {
      MoveTo(xy.x, xy.y, z);
    }
  }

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
    const float approach_z =
        static_cast<float>(z + config_.move_service.approach_height_delta_mm);
    const std::vector<float> approach = {
        static_cast<float>(x), static_cast<float>(y), approach_z,
        static_cast<float>(config_.move_service.pick_roll_rad),
        static_cast<float>(config_.move_service.pick_pitch_rad),
        static_cast<float>(config_.move_service.pick_yaw_rad)};
    if (!CallMove(approach) || !descend_) {
      return;
    }
    const std::vector<float> target = {
        static_cast<float>(x), static_cast<float>(y), static_cast<float>(z),
        static_cast<float>(config_.move_service.pick_roll_rad),
        static_cast<float>(config_.move_service.pick_pitch_rad),
        static_cast<float>(config_.move_service.pick_yaw_rad)};
    CallMove(target);
    CallMove(approach);
  }

  void SaveMarkedFrame(const cv::Mat& frame) const {
    try {
      const auto parent = std::filesystem::path(output_path_).parent_path();
      if (!parent.empty()) {
        std::filesystem::create_directories(parent);
      }
      cv::imwrite(output_path_, frame);
      ROS_INFO_STREAM("saved marked frame: " << output_path_);
    } catch (const std::exception& e) {
      ROS_WARN_STREAM("failed to save marked frame: " << e.what());
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_sub_;
  ros::ServiceClient move_client_;
  AppConfig config_;
  std::mutex mutex_;
  cv::Mat latest_frame_;
  const std::string window_name_ = "letbe_camera_to_arm_test";
  bool move_enable_ = false;
  bool move_to_standby_ = true;
  bool descend_ = false;
  bool freeze_first_frame_ = true;
  bool frozen_ = false;
  double fixed_z_mm_ = -99999.0;
  double move_mvacc_ = 500.0;
  double move_mvvelo_ = 200.0;
  double move_mvtime_ = 0.0;
  double move_mvradii_ = 0.0;
  int param_u_ = -1;
  int param_v_ = -1;
  bool param_click_done_ = false;
  std::string output_path_ = "/tmp/letbe_debug/camera_to_arm_click.png";
};

}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "camera_to_arm_test_node");
  letbe::CameraToArmTestNode node;
  if (!node.Init()) {
    return 1;
  }
  node.Spin();
  return 0;
}
