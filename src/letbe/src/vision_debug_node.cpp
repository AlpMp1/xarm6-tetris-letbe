#include <array>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <ros/ros.h>
#include <sensor_msgs/image_encodings.h>

#include "letbe/runtime_config.h"
#include "letbe/vision_pipeline.h"
#include "letbe/vision_report_io.h"

namespace letbe {
namespace {

std::string BuildCountSummary(const VisionResult& result) {
  std::ostringstream oss;
  oss << "total=" << result.total_targets;
  for (PieceColor color : ManagedPieceColors()) {
    const auto it = result.targets_by_color.find(color);
    const int count =
        it == result.targets_by_color.end() ? 0 : static_cast<int>(it->second.size());
    oss << " " << PieceColorToString(color) << "=" << count;
  }
  return oss.str();
}

}  // namespace

class VisionDebugNode {
 public:
  VisionDebugNode() : nh_(), pnh_("~"), image_transport_(nh_) {}

  bool Init() {
    std::string error;
    if (!LoadConfig(pnh_, &config_, &error)) {
      ROS_ERROR_STREAM("failed to load config: " << error);
      return false;
    }
    pnh_.param("save_every_n_frames", save_every_n_frames_, save_every_n_frames_);
    pnh_.param("show_window", show_window_, show_window_);
    pnh_.param("save_raw", save_raw_, save_raw_);
    pnh_.param("manual_save_on_enter", manual_save_on_enter_,
               manual_save_on_enter_);

    pipeline_ = std::make_unique<VisionPipeline>(config_);
    if (!pipeline_->Initialize(&error)) {
      ROS_ERROR_STREAM("failed to initialize vision pipeline: " << error);
      return false;
    }

    std::filesystem::create_directories(config_.vision.debug_output_dir);
    image_sub_ = image_transport_.subscribe(
        config_.camera.color_image_topic, 1, &VisionDebugNode::ImageCallback, this);
    ROS_INFO_STREAM("vision debug subscribed to " << config_.camera.color_image_topic
                                                  << ", output_dir="
                                                  << config_.vision.debug_output_dir
                                                  << ", save_every_n_frames="
                                                  << save_every_n_frames_
                                                  << ", manual_save_on_enter="
                                                  << (manual_save_on_enter_ ? "true" : "false"));
    return true;
  }

 private:
  void ImageCallback(const sensor_msgs::ImageConstPtr& msg) {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception& e) {
      ROS_ERROR_STREAM("cv_bridge conversion failed: " << e.what());
      return;
    }

    VisionResult result;
    std::string error;
    if (!pipeline_->Process(cv_ptr->image, &result, &error)) {
      ROS_ERROR_STREAM("vision pipeline failed: " << error);
      return;
    }

    ROS_INFO_STREAM_THROTTLE(1.0, BuildCountSummary(result));
    ++frame_index_;
    if (save_every_n_frames_ > 0 && frame_index_ % save_every_n_frames_ == 0) {
      SaveImages(cv_ptr->image, result);
    }

    if (show_window_) {
      cv::Mat display = result.annotated.clone();
      if (!display.empty()) {
        cv::putText(display, "Press ENTER to save vision report images",
                    cv::Point(20, display.rows - 20),
                    cv::FONT_HERSHEY_SIMPLEX, 0.65, cv::Scalar(0, 255, 255),
                    2, cv::LINE_AA);
        cv::imshow(config_.execution.vision_confirm_window_name, display);
      }
      const int key = cv::waitKey(30);
      if (manual_save_on_enter_ && (key == 10 || key == 13)) {
        SaveImages(cv_ptr->image, result);
      }
    }
  }

  void SaveImages(const cv::Mat& raw, const VisionResult& result) const {
    vision_report_io::SaveResult save_result;
    std::string error;
    if (!vision_report_io::SaveImages(config_.vision.debug_output_dir, result,
                                      raw, save_raw_, "", &save_result,
                                      &error)) {
      ROS_WARN_STREAM("failed to save debug images: " << error);
      return;
    }
    ROS_WARN_STREAM("saved vision report images: directory="
                    << save_result.directory.string()
                    << ", files=" << save_result.files.size());
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_sub_;
  AppConfig config_;
  std::unique_ptr<VisionPipeline> pipeline_;
  int save_every_n_frames_ = 0;
  bool show_window_ = true;
  bool save_raw_ = true;
  bool manual_save_on_enter_ = true;
  int frame_index_ = 0;
};

}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "vision_debug_node");
  letbe::VisionDebugNode node;
  if (!node.Init()) {
    return 1;
  }
  ros::spin();
  return 0;
}
