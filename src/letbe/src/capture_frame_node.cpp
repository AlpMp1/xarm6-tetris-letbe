#include <filesystem>
#include <string>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/imgcodecs.hpp>
#include <ros/ros.h>
#include <sensor_msgs/image_encodings.h>

#include "letbe/runtime_config.h"

namespace letbe {

class CaptureFrameNode {
 public:
  CaptureFrameNode() : nh_(), pnh_("~"), image_transport_(nh_) {}

  bool Init() {
    std::string error;
    if (!LoadConfig(pnh_, &config_, &error)) {
      ROS_ERROR_STREAM("failed to load config: " << error);
      return false;
    }
    pnh_.param("output", output_path_, output_path_);
    pnh_.param("exit_after_capture", exit_after_capture_, exit_after_capture_);

    image_sub_ = image_transport_.subscribe(
        config_.camera.color_image_topic, 1, &CaptureFrameNode::ImageCallback, this);
    ROS_INFO_STREAM("waiting for one camera frame on " << config_.camera.color_image_topic);
    return true;
  }

 private:
  void ImageCallback(const sensor_msgs::ImageConstPtr& msg) {
    if (captured_) {
      return;
    }

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception& e) {
      ROS_ERROR_STREAM("cv_bridge conversion failed: " << e.what());
      return;
    }

    try {
      const auto parent = std::filesystem::path(output_path_).parent_path();
      if (!parent.empty()) {
        std::filesystem::create_directories(parent);
      }
      if (!cv::imwrite(output_path_, cv_ptr->image)) {
        ROS_ERROR_STREAM("failed to write image: " << output_path_);
        return;
      }
    } catch (const std::exception& e) {
      ROS_ERROR_STREAM("failed to save frame: " << e.what());
      return;
    }

    captured_ = true;
    ROS_INFO_STREAM("saved frame: " << output_path_);
    if (exit_after_capture_) {
      ros::shutdown();
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_sub_;
  AppConfig config_;
  std::string output_path_ = "/tmp/letbe_debug/capture.png";
  bool exit_after_capture_ = true;
  bool captured_ = false;
};

}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "capture_frame_node");
  letbe::CaptureFrameNode node;
  if (!node.Init()) {
    return 1;
  }
  ros::spin();
  return 0;
}
