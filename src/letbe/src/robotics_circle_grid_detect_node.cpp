#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/imgcodecs.hpp>
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/image_encodings.h>

#include <orbbec_camera/json.hpp>

#include "letbe/asymmetric_circle_grid.h"
#include "letbe/robotics_calibration_types.h"

namespace letbe {
namespace robotics_calibration {
namespace {

using nlohmann::json;

void CreateParent(const std::string& path) {
  const std::filesystem::path parent =
      std::filesystem::path(path).parent_path();
  if (!parent.empty()) {
    std::filesystem::create_directories(parent);
  }
}

class RoboticsCircleGridDetectNode {
 public:
  RoboticsCircleGridDetectNode() : nh_(), pnh_("~"), image_transport_(nh_) {}

  bool Init() {
    pnh_.param("image_topic", image_topic_,
               std::string("/camera/color/image_rect_color"));
    pnh_.param("camera_info_topic", camera_info_topic_,
               std::string("/camera/color/camera_info"));
    pnh_.param("output_root", output_root_,
               std::string("/tmp/letbe_robotics_calib"));
    pnh_.param("cols", options_.cols, options_.cols);
    pnh_.param("rows", options_.rows, options_.rows);
    pnh_.param("spacing_mm", options_.spacing_mm, options_.spacing_mm);
    pnh_.param("use_rectified_image", use_rectified_image_,
               use_rectified_image_);
    pnh_.param("timeout_sec", timeout_sec_, 10.0);

    image_sub_ = image_transport_.subscribe(
        image_topic_, 1, &RoboticsCircleGridDetectNode::ImageCallback, this);
    camera_info_sub_ = nh_.subscribe(
        camera_info_topic_, 1, &RoboticsCircleGridDetectNode::CameraInfoCallback,
        this);
    timeout_timer_ = nh_.createWallTimer(
        ros::WallDuration(timeout_sec_),
        &RoboticsCircleGridDetectNode::TimeoutCallback, this, true);
    ROS_INFO_STREAM("robotics circle grid detect waiting on " << image_topic_);
    return true;
  }

  int exit_code() const { return exit_code_; }

 private:
  void CameraInfoCallback(const sensor_msgs::CameraInfoConstPtr& info) {
    if (received_camera_info_) {
      return;
    }
    camera_info_.K = cv::Mat::eye(3, 3, CV_64F);
    camera_info_.K.at<double>(0, 0) = info->K[0];  // fx
    camera_info_.K.at<double>(1, 1) = info->K[4];  // fy
    camera_info_.K.at<double>(0, 2) = info->K[2];  // cx
    camera_info_.K.at<double>(1, 2) = info->K[5];  // cy
    camera_info_.distortion = cv::Mat::zeros(5, 1, CV_64F);
    if (info->D.size() >= 5) {
      for (int i = 0; i < 5; ++i) {
        camera_info_.distortion.at<double>(i, 0) = info->D[i];
      }
    }
    received_camera_info_ = true;
  }

  void ImageCallback(const sensor_msgs::ImageConstPtr& message) {
    if (finished_) {
      return;
    }
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(message,
                                    sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception& error) {
      FinishFailure(std::string("CV_BRIDGE_ERROR: ") + error.what());
      return;
    }
    const cv::Mat frame = cv_ptr->image.clone();
    const AsymmetricCircleGridResult detection =
        DetectAsymmetricCircleGrid(frame, options_);

    SaveArtifacts(frame, detection);
    if (detection.ok) {
      FinishSuccess(detection);
    } else {
      // Keep waiting for a better frame until the timeout.
      ROS_WARN_STREAM_THROTTLE(
          1.0, "grid detection not ready: " << detection.status);
    }
  }

  void TimeoutCallback(const ros::WallTimerEvent&) {
    if (!finished_) {
      FinishFailure("CAMERA_TIMEOUT");
    }
  }

  void SaveArtifacts(const cv::Mat& frame,
                     const AsymmetricCircleGridResult& detection) {
    std::filesystem::create_directories(output_root_);
    const std::string clean_path = output_root_ + "/grid_clean.png";
    const std::string debug_path = output_root_ + "/grid_debug.png";
    const std::string centers_path = output_root_ + "/centers.csv";

    cv::imwrite(clean_path, frame);
    const cv::Mat debug =
        DrawCircleGridDebug(frame, detection.image_points, true);
    cv::imwrite(debug_path, debug);

    std::ofstream centers(centers_path);
    centers << "id,u,v\n";
    for (size_t i = 0; i < detection.image_points.size(); ++i) {
      centers << i << "," << detection.image_points[i].x << ","
              << detection.image_points[i].y << "\n";
    }
  }

  void FinishSuccess(const AsymmetricCircleGridResult& detection) {
    json result;
    result["ok"] = true;
    result["pattern"] = "asymmetric_circles";
    result["cols"] = options_.cols;
    result["rows"] = options_.rows;
    result["detected_points"] =
        static_cast<int>(detection.image_points.size());
    result["image_topic"] = image_topic_;
    result["camera_info_topic"] = camera_info_topic_;
    result["debug_image"] = output_root_ + "/grid_debug.png";

    if (detection.has_metric_scale && received_camera_info_ &&
        use_rectified_image_) {
      const BoardPoseEstimate pose = SolveBoardPose(
          detection.object_points, detection.image_points, camera_info_, true);
      result["board_pose_ok"] = pose.ok;
      result["solvePnP_reprojection_error_px"] = pose.reprojection_error_px;
    }

    CreateParent(output_root_ + "/result.json");
    std::ofstream output(output_root_ + "/result.json");
    output << result.dump(2) << "\n";
    output.close();

    finished_ = true;
    exit_code_ = 0;
    timeout_timer_.stop();
    image_sub_.shutdown();
    ROS_INFO_STREAM("ROBOTICS_GRID_OK points="
                    << detection.image_points.size()
                    << " debug=" << output_root_ + "/grid_debug.png");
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
    ROS_ERROR_STREAM("ROBOTICS_GRID_FAILED status=" << status);
    ros::shutdown();
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_sub_;
  ros::Subscriber camera_info_sub_;
  ros::WallTimer timeout_timer_;
  AsymmetricCircleGridOptions options_;
  CameraIntrinsics camera_info_;
  std::string image_topic_;
  std::string camera_info_topic_;
  std::string output_root_;
  bool use_rectified_image_ = true;
  bool received_camera_info_ = false;
  double timeout_sec_ = 10.0;
  bool finished_ = false;
  int exit_code_ = 1;
};

}  // namespace
}  // namespace robotics_calibration
}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "robotics_circle_grid_detect_node");
  letbe::robotics_calibration::RoboticsCircleGridDetectNode node;
  if (!node.Init()) {
    return 1;
  }
  ros::spin();
  return node.exit_code();
}
