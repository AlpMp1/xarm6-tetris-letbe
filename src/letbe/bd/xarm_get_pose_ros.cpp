#include "bd_csv_utils.h"

#include <ros/ros.h>
#include <xarm_msgs/RobotMsg.h>

#include <filesystem>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <string>
#include <vector>

namespace {

class PoseReader {
 public:
  explicit PoseReader(const std::string& topic) : topic_(topic) {
    sub_ = nh_.subscribe(topic_, 1, &PoseReader::Callback, this);
  }

  bool Wait(double timeout_sec) {
    const ros::Time deadline = ros::Time::now() + ros::Duration(timeout_sec);
    ros::Rate rate(50);
    while (ros::ok() && ros::Time::now() < deadline) {
      ros::spinOnce();
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (have_pose_) {
          return true;
        }
      }
      rate.sleep();
    }
    return false;
  }

  std::vector<float> Pose() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return pose_;
  }

 private:
  void Callback(const xarm_msgs::RobotMsg::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    pose_ = std::vector<float>(msg->pose.begin(), msg->pose.end());
    have_pose_ = pose_.size() >= 6;
  }

  ros::NodeHandle nh_;
  ros::Subscriber sub_;
  std::string topic_;
  mutable std::mutex mutex_;
  std::vector<float> pose_;
  bool have_pose_ = false;
};

void PrintUsage(const char* executable) {
  std::cout << "Usage: " << executable
            << " [--pose-topic /xarm/xarm_states] [--timeout 3.0]"
            << " [--label p01] [--append pairs.csv]\n";
}

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "bd_xarm_get_pose_ros");

  std::string pose_topic = "/xarm/xarm_states";
  std::string label;
  std::filesystem::path csv_path;
  double timeout_sec = 3.0;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      PrintUsage(argv[0]);
      return 0;
    } else if (arg == "--pose-topic" && i + 1 < argc) {
      pose_topic = argv[++i];
    } else if (arg == "--timeout" && i + 1 < argc) {
      timeout_sec = std::stod(argv[++i]);
    } else if (arg == "--label" && i + 1 < argc) {
      label = argv[++i];
    } else if (arg == "--append" && i + 1 < argc) {
      csv_path = argv[++i];
    } else {
      std::cerr << "unknown or incomplete argument: " << arg << "\n";
      PrintUsage(argv[0]);
      return 1;
    }
  }

  if (!csv_path.empty() && label.empty()) {
    std::cerr << "--append requires --label\n";
    return 1;
  }

  PoseReader reader(pose_topic);
  if (!reader.Wait(timeout_sec)) {
    std::cerr << "[bd_xarm_get_pose_ros] timeout waiting for " << pose_topic << "\n";
    return 1;
  }

  const std::vector<float> pose = reader.Pose();
  std::cout << std::fixed << std::setprecision(6)
            << "[bd_xarm_get_pose_ros] pose=[" << pose[0] << ", " << pose[1]
            << ", " << pose[2] << ", " << pose[3] << ", " << pose[4]
            << ", " << pose[5] << "]\n";

  if (!csv_path.empty()) {
    std::vector<letbe::bd::CalibrationPairRow> rows =
        letbe::bd::LoadCalibrationRows(csv_path);
    letbe::bd::CalibrationPairRow* row =
        letbe::bd::FindOrCreateCalibrationRow(&rows, label);
    row->robot_x = pose[0];
    row->robot_y = pose[1];
    row->robot_z = pose[2];
    row->robot_roll = pose[3];
    row->robot_pitch = pose[4];
    row->robot_yaw = pose[5];
    if (!letbe::bd::SaveCalibrationRows(csv_path, rows)) {
      std::cerr << "failed to update csv: " << csv_path << "\n";
      return 1;
    }
    std::cout << "[bd_xarm_get_pose_ros] updated csv=" << csv_path
              << " label=" << label << "\n";
  }

  return 0;
}
