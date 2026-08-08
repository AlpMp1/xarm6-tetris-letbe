#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <ros/ros.h>
#include <sensor_msgs/image_encodings.h>
#include <xarm_msgs/Move.h>

#include "letbe/runtime_config.h"
#include "letbe/vision_pipeline.h"

namespace letbe {
namespace {

struct PickCandidate {
  int index = 0;
  PieceColor color = PieceColor::UNKNOWN;
  cv::Point2d pixel;
  cv::Point2d robot_xy;
  double z = 0.0;
  double yaw = 0.0;
};

std::string FormatCandidate(const PickCandidate& candidate) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2)
      << "#" << candidate.index
      << " color=" << PieceColorToString(candidate.color)
      << " pixel=(" << candidate.pixel.x << "," << candidate.pixel.y << ")"
      << " robot=(" << candidate.robot_xy.x << "," << candidate.robot_xy.y
      << "," << candidate.z << ")"
      << " yaw=" << candidate.yaw;
  return oss.str();
}

std::vector<PickCandidate> BuildPickCandidates(const VisionResult& result,
                                               const AppConfig& config,
                                               bool apply_pick_x_offset,
                                               double fixed_z_mm,
                                               double z_offset_mm,
                                               int max_targets) {
  std::vector<PickCandidate> candidates;
  for (PieceColor color : ManagedPieceColors()) {
    const auto it = result.targets_by_color.find(color);
    if (it == result.targets_by_color.end()) {
      continue;
    }
    for (const Target& target : it->second) {
      cv::Point2d robot_xy = ApplyPlanarTransform(config.calibration.pick_transform,
                                                  target.pick_point.x,
                                                  target.pick_point.y);
      if (!IsFinitePoint(robot_xy)) {
        continue;
      }
      if (apply_pick_x_offset) {
        robot_xy.x += PickXOffsetMmForColor(config.execution, color);
      }
      const double z = fixed_z_mm > -10000.0
                           ? fixed_z_mm
                           : EvaluateHeightModel(config.move_service.pick_z_model,
                                                 robot_xy.x, robot_xy.y);
      PickCandidate candidate;
      candidate.color = color;
      candidate.pixel = target.pick_point;
      candidate.robot_xy = robot_xy;
      candidate.z = z + z_offset_mm;
      candidate.yaw = target.yaw;
      candidates.push_back(candidate);
    }
  }

  std::sort(candidates.begin(), candidates.end(),
            [](const PickCandidate& lhs, const PickCandidate& rhs) {
              if (std::abs(lhs.pixel.y - rhs.pixel.y) < 20.0) {
                return lhs.pixel.x < rhs.pixel.x;
              }
              return lhs.pixel.y < rhs.pixel.y;
            });

  if (max_targets > 0 && static_cast<int>(candidates.size()) > max_targets) {
    candidates.resize(static_cast<std::size_t>(max_targets));
  }
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    candidates[i].index = static_cast<int>(i) + 1;
  }
  return candidates;
}

void DrawCandidates(cv::Mat* image, const std::vector<PickCandidate>& candidates) {
  if (image == nullptr || image->empty()) {
    return;
  }
  for (const PickCandidate& candidate : candidates) {
    const cv::Point p(cvRound(candidate.pixel.x), cvRound(candidate.pixel.y));
    cv::drawMarker(*image, p, cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 18, 2,
                   cv::LINE_AA);
    cv::circle(*image, p, 10, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
    cv::putText(*image,
                std::to_string(candidate.index) + ":" +
                    PieceColorToString(candidate.color),
                p + cv::Point(10, -10), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
  }
}

}  // namespace

class VisionPickVerifyNode {
 public:
  VisionPickVerifyNode() : nh_(), pnh_("~"), image_transport_(nh_) {}

  bool Init() {
    std::string error;
    if (!LoadConfig(pnh_, &config_, &error)) {
      ROS_ERROR_STREAM("failed to load config: " << error);
      return false;
    }

    pnh_.param("move_enable", move_enable_, move_enable_);
    pnh_.param("move_to_standby", move_to_standby_, move_to_standby_);
    pnh_.param("descend", descend_, descend_);
    pnh_.param("require_expected_count", require_expected_count_,
               require_expected_count_);
    pnh_.param("apply_pick_x_offset", apply_pick_x_offset_,
               apply_pick_x_offset_);
    pnh_.param("apply_green_offset", apply_pick_x_offset_,
               apply_pick_x_offset_);
    pnh_.param("fixed_z_mm", fixed_z_mm_, fixed_z_mm_);
    pnh_.param("z_offset_mm", z_offset_mm_, z_offset_mm_);
    pnh_.param("max_targets", max_targets_, max_targets_);
    pnh_.param("mvacc", move_mvacc_, config_.move_service.move_mvacc);
    pnh_.param("mvvelo", move_mvvelo_, config_.move_service.move_mvvelo);
    pnh_.param("mvtime", move_mvtime_, config_.move_service.move_mvtime);
    pnh_.param("mvradii", move_mvradii_, 0.0);
    pnh_.param("approach_delta_mm", approach_delta_mm_,
               config_.move_service.approach_height_delta_mm);
    pnh_.param("pause_between_points_sec", pause_between_points_sec_,
               pause_between_points_sec_);
    pnh_.param("touch_hold_sec", touch_hold_sec_, touch_hold_sec_);
    pnh_.param("debug_output", debug_output_path_, debug_output_path_);

    pipeline_ = std::make_unique<VisionPipeline>(config_);
    if (!pipeline_->Initialize(&error)) {
      ROS_ERROR_STREAM("failed to initialize vision pipeline: " << error);
      return false;
    }

    move_client_ =
        nh_.serviceClient<xarm_msgs::Move>(config_.move_service.move_line_service);
    if (move_enable_ && move_to_standby_) {
      SetWaitForFinish(true);
      ROS_INFO("moving to standby_pose before capturing verification frame");
      if (!CallMove(config_.execution.standby_pose)) {
        ROS_ERROR("failed to move to standby_pose");
        return false;
      }
    }

    image_sub_ = image_transport_.subscribe(
        config_.camera.color_image_topic, 1, &VisionPickVerifyNode::ImageCallback, this);
    ROS_INFO_STREAM("vision pick verify subscribed to "
                    << config_.camera.color_image_topic
                    << "; move_enable=" << move_enable_
                    << ", descend=" << descend_
                    << ", require_expected_count=" << require_expected_count_);
    return true;
  }

 private:
  void ImageCallback(const sensor_msgs::ImageConstPtr& msg) {
    if (processed_) {
      return;
    }
    processed_ = true;

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception& e) {
      ROS_ERROR_STREAM("cv_bridge conversion failed: " << e.what());
      ros::shutdown();
      return;
    }

    VisionResult result;
    std::string error;
    if (!pipeline_->Process(cv_ptr->image, &result, &error)) {
      ROS_ERROR_STREAM("vision pipeline failed: " << error);
      ros::shutdown();
      return;
    }

    ROS_INFO_STREAM("detected targets=" << result.total_targets
                    << ", expected=" << config_.vision.expected_total_targets);
    if (!result.execution_ready) {
      ROS_ERROR_STREAM("vision pick verify blocked: " << result.gate.block_reason);
      SaveDebug(result, {});
      ros::shutdown();
      return;
    }
    if (require_expected_count_ &&
        result.total_targets != config_.vision.expected_total_targets) {
      ROS_ERROR("detected count does not match expected_total_targets; refusing to move");
      SaveDebug(result, {});
      ros::shutdown();
      return;
    }

    std::vector<PickCandidate> candidates =
        BuildPickCandidates(result, config_, apply_pick_x_offset_, fixed_z_mm_,
                            z_offset_mm_, max_targets_);
    if (candidates.empty()) {
      ROS_ERROR("no finite pick candidates generated");
      SaveDebug(result, candidates);
      ros::shutdown();
      return;
    }

    for (const PickCandidate& candidate : candidates) {
      ROS_INFO_STREAM(FormatCandidate(candidate));
    }
    SaveDebug(result, candidates);

    if (move_enable_) {
      ExecuteCandidates(candidates);
    } else {
      ROS_INFO("move_enable=false, not moving robot");
    }

    ros::shutdown();
  }

  void ExecuteCandidates(const std::vector<PickCandidate>& candidates) {
    SetWaitForFinish(true);
    for (const PickCandidate& candidate : candidates) {
      ROS_INFO_STREAM("verifying " << FormatCandidate(candidate));
      if (!MoveToCandidate(candidate)) {
        ROS_ERROR_STREAM("failed while verifying candidate #" << candidate.index);
        return;
      }
      if (pause_between_points_sec_ > 0.0) {
        ros::Duration(pause_between_points_sec_).sleep();
      }
    }
  }

  bool MoveToCandidate(const PickCandidate& candidate) {
    const float approach_z = static_cast<float>(candidate.z + approach_delta_mm_);
    const std::vector<float> approach = {
        static_cast<float>(candidate.robot_xy.x),
        static_cast<float>(candidate.robot_xy.y),
        approach_z,
        static_cast<float>(config_.move_service.pick_roll_rad),
        static_cast<float>(config_.move_service.pick_pitch_rad),
        static_cast<float>(config_.move_service.pick_yaw_rad)};
    if (!CallMove(approach)) {
      return false;
    }
    if (!descend_) {
      return true;
    }

    const std::vector<float> target = {
        static_cast<float>(candidate.robot_xy.x),
        static_cast<float>(candidate.robot_xy.y),
        static_cast<float>(candidate.z),
        static_cast<float>(config_.move_service.pick_roll_rad),
        static_cast<float>(config_.move_service.pick_pitch_rad),
        static_cast<float>(config_.move_service.pick_yaw_rad)};
    if (!CallMove(target)) {
      return false;
    }
    if (touch_hold_sec_ > 0.0) {
      ros::Duration(touch_hold_sec_).sleep();
    }
    return CallMove(approach);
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

  void SaveDebug(const VisionResult& result,
                 const std::vector<PickCandidate>& candidates) const {
    if (debug_output_path_.empty()) {
      return;
    }
    try {
      cv::Mat debug = result.annotated.empty() ? cv::Mat() : result.annotated.clone();
      if (!debug.empty()) {
        DrawCandidates(&debug, candidates);
        const auto parent = std::filesystem::path(debug_output_path_).parent_path();
        if (!parent.empty()) {
          std::filesystem::create_directories(parent);
        }
        cv::imwrite(debug_output_path_, debug);
        ROS_INFO_STREAM("saved pick verification debug image: " << debug_output_path_);
      }
    } catch (const std::exception& e) {
      ROS_WARN_STREAM("failed to save debug image: " << e.what());
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_sub_;
  ros::ServiceClient move_client_;
  AppConfig config_;
  std::unique_ptr<VisionPipeline> pipeline_;
  bool processed_ = false;
  bool move_enable_ = true;
  bool move_to_standby_ = false;
  bool descend_ = false;
  bool require_expected_count_ = false;
  bool apply_pick_x_offset_ = true;
  double fixed_z_mm_ = -99999.0;
  double z_offset_mm_ = 0.0;
  int max_targets_ = 0;
  double move_mvacc_ = 500.0;
  double move_mvvelo_ = 200.0;
  double move_mvtime_ = 0.0;
  double move_mvradii_ = 0.0;
  double approach_delta_mm_ = 20.0;
  double pause_between_points_sec_ = 0.4;
  double touch_hold_sec_ = 0.1;
  std::string debug_output_path_ = "/tmp/letbe_debug/vision_pick_verify.png";
};

}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "vision_pick_verify_node");
  letbe::VisionPickVerifyNode node;
  if (!node.Init()) {
    return 1;
  }
  ros::spin();
  return 0;
}
