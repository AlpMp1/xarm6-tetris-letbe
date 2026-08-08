#include <filesystem>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/imgcodecs.hpp>
#include <ros/ros.h>
#include <sensor_msgs/image_encodings.h>

#include "letbe/circle_center_mvp.h"

namespace letbe {
namespace calibration {

class CircleCenterMvpNode {
 public:
  CircleCenterMvpNode()
      : nh_(), pnh_("~"), image_transport_(nh_) {}

  bool Init() {
    pnh_.param("image_topic", image_topic_,
               std::string("/camera/color/image_rect_color"));
    pnh_.param("output", output_,
               std::string("/tmp/letbe_circle_center_mvp.png"));
    pnh_.param("mask_output", mask_output_,
               std::string("/tmp/letbe_circle_center_mvp_mask.png"));
    pnh_.param("expected_width", expected_width_, 1280);
    pnh_.param("expected_height", expected_height_, 720);
    pnh_.param("timeout_sec", timeout_sec_, 5.0);
    pnh_.param("frame_count", options_.frame_count, options_.frame_count);
    pnh_.param("min_valid_frames", options_.min_valid_frames,
               options_.min_valid_frames);

    if (options_.frame_count <= 0 || options_.min_valid_frames <= 0 ||
        options_.min_valid_frames > options_.frame_count ||
        expected_width_ <= 0 || expected_height_ <= 0 || timeout_sec_ <= 0.0) {
      ROS_ERROR("invalid circle center MVP parameters");
      return false;
    }

    frames_.reserve(static_cast<std::size_t>(options_.frame_count));
    detections_.reserve(static_cast<std::size_t>(options_.frame_count));
    image_sub_ = image_transport_.subscribe(
        image_topic_, 1, &CircleCenterMvpNode::ImageCallback, this);
    timeout_timer_ = nh_.createWallTimer(
        ros::WallDuration(timeout_sec_),
        &CircleCenterMvpNode::TimeoutCallback, this, true);
    ROS_INFO_STREAM("circle center MVP waiting for " << options_.frame_count
                    << " frames on " << image_topic_);
    return true;
  }

  int exit_code() const { return exit_code_; }

 private:
  void ImageCallback(const sensor_msgs::ImageConstPtr& message) {
    if (finished_) {
      return;
    }
    if (!message->header.stamp.isZero() &&
        message->header.stamp == last_stamp_) {
      return;
    }
    if (static_cast<int>(message->width) != expected_width_ ||
        static_cast<int>(message->height) != expected_height_) {
      FinishFailure("INVALID_IMAGE_SIZE");
      return;
    }

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(
          message, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception& error) {
      FinishFailure(std::string("CV_BRIDGE_ERROR: ") + error.what());
      return;
    }

    last_stamp_ = message->header.stamp;
    frames_.push_back(cv_ptr->image.clone());
    detections_.push_back(DetectCircleCenter(frames_.back(), options_));
    ROS_INFO_STREAM("circle frame " << frames_.size() << "/"
                    << options_.frame_count << " status="
                    << detections_.back().status);

    if (frames_.size() == static_cast<std::size_t>(options_.frame_count)) {
      FinishSuccess();
    }
  }

  void TimeoutCallback(const ros::WallTimerEvent&) {
    if (!finished_) {
      FinishFailure("CAMERA_TIMEOUT");
    }
  }

  void FinishSuccess() {
    const CircleBatchResult batch = FuseCircleCenters(detections_, options_);
    if (!batch.ok) {
      FinishFailure(batch.status);
      return;
    }

    const CircleFrameResult& representative =
        detections_[batch.representative_index];
    const cv::Mat annotated = DrawCircleCenterResult(
        frames_[batch.representative_index], representative, batch);
    try {
      CreateParent(output_);
      CreateParent(mask_output_);
      if (!cv::imwrite(output_, annotated)) {
        FinishFailure("ANNOTATED_WRITE_FAILED");
        return;
      }
      if (!mask_output_.empty() &&
          !cv::imwrite(mask_output_, representative.mask)) {
        FinishFailure("MASK_WRITE_FAILED");
        return;
      }
    } catch (const std::exception& error) {
      FinishFailure(std::string("OUTPUT_ERROR: ") + error.what());
      return;
    }

    finished_ = true;
    exit_code_ = 0;
    timeout_timer_.stop();
    image_sub_.shutdown();
    ROS_INFO_STREAM("CIRCLE_MVP_OK center=(" << batch.center.x << ","
                    << batch.center.y << ") valid_frames="
                    << batch.valid_frames << " mad_px="
                    << batch.center_mad_px << " max_error_px="
                    << batch.center_max_error_px << " midpoint_error_px="
                    << representative.midpoint_error_px << " output="
                    << output_ << " mask=" << mask_output_);
    ros::shutdown();
  }

  void FinishFailure(const std::string& status) {
    if (finished_) {
      return;
    }
    finished_ = true;
    exit_code_ = 2;
    timeout_timer_.stop();
    image_sub_.shutdown();
    ROS_ERROR_STREAM("CIRCLE_MVP_FAILED status=" << status);
    ros::shutdown();
  }

  static void CreateParent(const std::string& path) {
    const std::filesystem::path parent =
        std::filesystem::path(path).parent_path();
    if (!parent.empty()) {
      std::filesystem::create_directories(parent);
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_sub_;
  ros::WallTimer timeout_timer_;
  CircleMvpOptions options_;
  std::vector<cv::Mat> frames_;
  std::vector<CircleFrameResult> detections_;
  ros::Time last_stamp_;
  std::string image_topic_;
  std::string output_;
  std::string mask_output_;
  int expected_width_ = 1280;
  int expected_height_ = 720;
  double timeout_sec_ = 5.0;
  bool finished_ = false;
  int exit_code_ = 1;
};

}  // namespace calibration
}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "circle_center_mvp_node");
  letbe::calibration::CircleCenterMvpNode node;
  if (!node.Init()) {
    return 1;
  }
  ros::spin();
  return node.exit_code();
}
