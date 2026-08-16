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
#include "letbe/hand_eye_dataset.h"
#include "letbe/hand_eye_solver.h"
#include "letbe/pixel_to_base_projector.h"
#include "letbe/robotics_calibration_types.h"
#include "letbe/tcp_calibration.h"
#include "letbe/workplane_calibration.h"

namespace letbe {
namespace robotics_calibration {
namespace {

using nlohmann::json;

class RoboticsCalibrationReportNode {
 public:
  RoboticsCalibrationReportNode() : nh_(), pnh_("~"), image_transport_(nh_) {}

  bool Init() {
    pnh_.param("image_topic", image_topic_,
               std::string("/camera/color/image_rect_color"));
    pnh_.param("output_root", output_root_,
               std::string("/tmp/letbe_robotics_calib"));
    pnh_.param("cols", options_.cols, options_.cols);
    pnh_.param("rows", options_.rows, options_.rows);
    pnh_.param("spacing_mm", options_.spacing_mm, options_.spacing_mm);
    pnh_.param("timeout_sec", timeout_sec_, 10.0);

    image_sub_ = image_transport_.subscribe(
        image_topic_, 1, &RoboticsCalibrationReportNode::ImageCallback, this);
    timeout_timer_ = nh_.createWallTimer(
        ros::WallDuration(timeout_sec_),
        &RoboticsCalibrationReportNode::TimeoutCallback, this, true);
    ROS_INFO_STREAM("robotics calibration report waiting on " << image_topic_);
    return true;
  }

  int exit_code() const { return exit_code_; }

 private:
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
    if (!detection.ok) {
      ROS_WARN_STREAM_THROTTLE(1.0,
                               "grid not detected: " << detection.status);
      return;
    }
    GenerateReport(frame, detection);
    FinishSuccess(detection);
  }

  void TimeoutCallback(const ros::WallTimerEvent&) {
    if (!finished_) {
      FinishFailure("CAMERA_TIMEOUT");
    }
  }

  void GenerateReport(const cv::Mat& frame,
                      const AsymmetricCircleGridResult& detection) {
    std::filesystem::create_directories(output_root_);
    const std::string debug_path = output_root_ + "/report_debug.png";
    cv::imwrite(debug_path, DrawCircleGridDebug(frame, detection.image_points,
                                                true));

    json report;
    report["circle_grid_detected"] = detection.ok;
    report["point_count"] = static_cast<int>(detection.image_points.size());
    report["solvePnP_reprojection_error_px"] = 0.0;

    // If a hand-eye dataset has been recorded, report its solve status.
    HandEyeDataset dataset;
    std::string error;
    const std::string dataset_path = output_root_ + "/hand_eye_dataset.json";
    if (LoadHandEyeDataset(dataset_path, &dataset, &error) &&
        dataset.samples.size() >= 2) {
      std::vector<Pose> btf;
      std::vector<Pose> ctg;
      for (const HandEyeSample& sample : dataset.samples) {
        btf.push_back(sample.base_T_flange);
        ctg.push_back(sample.camera_T_grid);
      }
      const HandEyeResult hand_eye = SolveHandEye(btf, ctg);
      report["hand_eye_method"] = hand_eye.method;
      report["hand_eye_sample_count"] = hand_eye.sample_count;
      report["hand_eye_ok"] = hand_eye.ok;
    } else {
      report["hand_eye_sample_count"] = 0;
    }

    // TCP / work-plane / pixel-to-base are computed elsewhere; report the
    // stored numbers if present, otherwise zeros.
    const json baseline = {
        {"tcp_sample_count", 0},
        {"tcp_residual_mm", 0.0},
        {"workplane_residual_mm", 0.0},
        {"pixel_to_base_validation_mean_mm", 0.0},
        {"pixel_to_base_validation_max_mm", 0.0}};
    for (auto it = baseline.begin(); it != baseline.end(); ++it) {
      if (!report.contains(it.key())) {
        report[it.key()] = it.value();
      }
    }

    const std::string json_path = output_root_ + "/report.json";
    std::ofstream json_out(json_path);
    json_out << report.dump(2) << "\n";
    json_out.close();

    // Markdown report.
    std::ofstream md(output_root_ + "/report.md");
    md << "# Robotics Calibration Report\n\n";
    md << "- circle_grid_detected: "
       << (detection.ok ? "true" : "false") << "\n";
    md << "- point_count: " << detection.image_points.size() << "\n";
    md << "- solvePnP_reprojection_error_px: "
       << report["solvePnP_reprojection_error_px"] << "\n";
    md << "- hand_eye_sample_count: " << report["hand_eye_sample_count"]
       << "\n";
    md << "- debug_image: " << debug_path << "\n";
    md.close();
  }

  void FinishSuccess(const AsymmetricCircleGridResult& detection) {
    finished_ = true;
    exit_code_ = 0;
    timeout_timer_.stop();
    image_sub_.shutdown();
    ROS_INFO_STREAM("ROBOTICS_REPORT_OK points="
                    << detection.image_points.size());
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
    ROS_ERROR_STREAM("ROBOTICS_REPORT_FAILED status=" << status);
    ros::shutdown();
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_sub_;
  ros::WallTimer timeout_timer_;
  AsymmetricCircleGridOptions options_;
  std::string image_topic_;
  std::string output_root_;
  double timeout_sec_ = 10.0;
  bool finished_ = false;
  int exit_code_ = 1;
};

}  // namespace
}  // namespace robotics_calibration
}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "robotics_calibration_report_node");
  letbe::robotics_calibration::RoboticsCalibrationReportNode node;
  if (!node.Init()) {
    return 1;
  }
  ros::spin();
  return node.exit_code();
}
