#include <array>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <ros/ros.h>
#include <sensor_msgs/image_encodings.h>

#include "letbe/runtime_config.h"
#include "letbe/vision_pipeline.h"

namespace letbe {
namespace {

constexpr double kRadToDeg = 180.0 / CV_PI;

struct Scenario {
  std::string name;
  std::string display_name;
  AppConfig config;
  VisionResult result;
  std::string error;
  bool ok = false;
};

std::string BoolText(bool value) {
  return value ? "true" : "false";
}

std::string CsvEscape(const std::string& value) {
  if (value.find_first_of(",\"\n\r") == std::string::npos) {
    return value;
  }
  std::string output = "\"";
  for (char ch : value) {
    output += ch == '"' ? "\"\"" : std::string(1, ch);
  }
  output += "\"";
  return output;
}

std::string Stamp() {
  std::ostringstream oss;
  oss << ros::Time::now().toNSec();
  return oss.str();
}

double PercentReduction(double baseline, double value) {
  if (baseline <= 1e-9) {
    return 0.0;
  }
  return (baseline - value) / baseline * 100.0;
}

double SumRotationDeg(const VisionResult& result) {
  double total = 0.0;
  for (const RobotCommand& command : result.commands) {
    total += command.path_rotation_rad * kRadToDeg;
  }
  return total;
}

double SumTranslationMm(const VisionResult& result) {
  double total = 0.0;
  for (const RobotCommand& command : result.commands) {
    total += command.path_translation_mm;
  }
  return total;
}

double SumScore(const VisionResult& result) {
  double total = 0.0;
  for (const RobotCommand& command : result.commands) {
    total += command.path_score;
  }
  return total;
}

double MaxStepRotationDeg(const VisionResult& result) {
  double max_rotation = 0.0;
  for (const RobotCommand& command : result.commands) {
    max_rotation =
        std::max(max_rotation, command.path_rotation_rad * kRadToDeg);
  }
  return max_rotation;
}

std::string FormatFixed(double value, int precision = 2) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision) << value;
  return oss.str();
}

void ConfigureAngleScenario(AppConfig* config,
                            bool equivalence_enabled,
                            bool continuity_enabled) {
  config->path_optimization.enabled = false;
  config->path_optimization.mode = "legacy";
  config->yaw_continuity.place_yaw_equivalence_enabled = equivalence_enabled;
  config->yaw_continuity.enabled = continuity_enabled;
  config->yaw_continuity.j6_guard_enabled = false;
}

bool RunScenario(const cv::Mat& frame, Scenario* scenario) {
  if (scenario == nullptr) {
    return false;
  }
  VisionPipeline pipeline(scenario->config);
  if (!pipeline.Initialize(&scenario->error)) {
    scenario->ok = false;
    return false;
  }
  scenario->ok = pipeline.Process(frame, &scenario->result, &scenario->error);
  return scenario->ok;
}

void WriteSummary(const std::filesystem::path& dir,
                  const std::vector<Scenario>& scenarios) {
  std::ofstream csv(dir / "angle_static_summary.csv");
  csv << std::fixed << std::setprecision(3);
  csv << "scenario,equivalence_enabled,continuity_enabled,total_rotation_deg,"
         "rotation_reduction_deg,rotation_reduction_percent,total_translation_mm,"
         "score,commands,total_targets,ok,error\n";
  const double baseline_rotation = SumRotationDeg(scenarios.front().result);
  for (const Scenario& scenario : scenarios) {
    const double rotation = SumRotationDeg(scenario.result);
    csv << scenario.name << ","
        << BoolText(scenario.config.yaw_continuity.place_yaw_equivalence_enabled)
        << "," << BoolText(scenario.config.yaw_continuity.enabled) << ","
        << rotation << "," << (baseline_rotation - rotation) << ","
        << PercentReduction(baseline_rotation, rotation) << ","
        << SumTranslationMm(scenario.result) << ","
        << SumScore(scenario.result) << ","
        << scenario.result.commands.size() << ","
        << scenario.result.total_targets << ","
        << BoolText(scenario.ok) << ","
        << CsvEscape(scenario.error) << "\n";
  }
}

void WriteCompactReport(const std::filesystem::path& dir,
                        const std::vector<Scenario>& scenarios) {
  const double baseline_rotation = SumRotationDeg(scenarios.front().result);
  double best_reduction = -1.0;
  const Scenario* best = &scenarios.front();
  for (const Scenario& scenario : scenarios) {
    const double reduction = PercentReduction(
        baseline_rotation, SumRotationDeg(scenario.result));
    if (reduction > best_reduction) {
      best_reduction = reduction;
      best = &scenario;
    }
  }

  std::ofstream csv(dir / "angle_static_report.csv");
  csv << std::fixed << std::setprecision(2);
  csv << "方案,等价角,连续化,总转角_deg,减少_deg,减少_percent,"
         "平均每步转角_deg,最大单步转角_deg,结论\n";
  for (const Scenario& scenario : scenarios) {
    const double rotation = SumRotationDeg(scenario.result);
    const double reduction_deg = baseline_rotation - rotation;
    const double reduction_percent = PercentReduction(baseline_rotation, rotation);
    const double avg_rotation =
        scenario.result.commands.empty()
            ? 0.0
            : rotation / static_cast<double>(scenario.result.commands.size());
    const std::string conclusion =
        &scenario == &scenarios.front()
            ? "原始对照组"
            : "累计转角减少" + FormatFixed(reduction_percent, 2) + "%";
    csv << scenario.display_name << ","
        << (scenario.config.yaw_continuity.place_yaw_equivalence_enabled ? "开"
                                                                         : "关")
        << "," << (scenario.config.yaw_continuity.enabled ? "开" : "关")
        << "," << rotation << ","
        << reduction_deg << ","
        << reduction_percent << ","
        << avg_rotation << ","
        << MaxStepRotationDeg(scenario.result) << ","
        << conclusion << "\n";
  }

  std::ofstream md(dir / "angle_static_report.md");
  md << std::fixed << std::setprecision(2);
  md << "# 静态角度速度优化精简表\n\n";
  md << "| 方案 | 等价角 | 连续化 | 总转角/deg | 减少/deg | 降幅/% | 平均每步/deg | 最大单步/deg |\n";
  md << "|---|---|---|---:|---:|---:|---:|---:|\n";
  for (const Scenario& scenario : scenarios) {
    const double rotation = SumRotationDeg(scenario.result);
    const double avg_rotation =
        scenario.result.commands.empty()
            ? 0.0
            : rotation / static_cast<double>(scenario.result.commands.size());
    md << "| " << scenario.display_name << " | "
       << (scenario.config.yaw_continuity.place_yaw_equivalence_enabled ? "开"
                                                                        : "关")
       << " | " << (scenario.config.yaw_continuity.enabled ? "开" : "关")
       << " | " << rotation
       << " | " << (baseline_rotation - rotation)
       << " | " << PercentReduction(baseline_rotation, rotation)
       << " | " << avg_rotation
       << " | " << MaxStepRotationDeg(scenario.result) << " |\n";
  }
  const double best_rotation = SumRotationDeg(best->result);
  md << "\n结论：静态角度指标下，`" << best->display_name
     << "` 最优，累计 TCP yaw 转角从 " << baseline_rotation
     << " deg 降到 " << best_rotation
     << " deg，减少 " << (baseline_rotation - best_rotation)
     << " deg，降幅 "
     << PercentReduction(baseline_rotation, best_rotation) << "%。\n";
}

void WriteStepCompare(const std::filesystem::path& dir,
                      const std::vector<Scenario>& scenarios) {
  std::ofstream csv(dir / "angle_static_step_compare.csv");
  csv << std::fixed << std::setprecision(3);
  csv << "step,color,baseline_rotation_deg,equivalence_only_rotation_deg,"
         "continuity_only_rotation_deg,both_rotation_deg,"
         "equivalence_only_reduction_percent,continuity_only_reduction_percent,"
         "both_reduction_percent,baseline_pick_yaw_deg,baseline_place_yaw_deg,"
         "equivalence_pick_yaw_deg,equivalence_place_yaw_deg,"
         "continuity_pick_yaw_deg,continuity_place_yaw_deg,"
         "both_pick_yaw_deg,both_place_yaw_deg\n";

  const std::size_t count = scenarios.front().result.commands.size();
  for (std::size_t i = 0; i < count; ++i) {
    const RobotCommand& baseline = scenarios[0].result.commands[i];
    const double baseline_rotation = baseline.path_rotation_rad * kRadToDeg;
    csv << (i + 1) << ","
        << PieceColorToString(baseline.placement.color) << ","
        << baseline_rotation;

    for (std::size_t s = 1; s < scenarios.size(); ++s) {
      const double rotation =
          scenarios[s].result.commands[i].path_rotation_rad * kRadToDeg;
      csv << "," << rotation;
    }
    for (std::size_t s = 1; s < scenarios.size(); ++s) {
      const double rotation =
          scenarios[s].result.commands[i].path_rotation_rad * kRadToDeg;
      csv << "," << PercentReduction(baseline_rotation, rotation);
    }

    csv << "," << baseline.pick_yaw_rad * kRadToDeg
        << "," << baseline.place_yaw_rad * kRadToDeg;
    for (std::size_t s = 1; s < scenarios.size(); ++s) {
      const RobotCommand& command = scenarios[s].result.commands[i];
      csv << "," << command.pick_yaw_rad * kRadToDeg
          << "," << command.place_yaw_rad * kRadToDeg;
    }
    csv << "\n";
  }
}

void WriteCommandDetails(const std::filesystem::path& dir,
                         const Scenario& scenario) {
  std::ofstream csv(dir / (scenario.name + "_commands.csv"));
  csv << std::fixed << std::setprecision(3);
  csv << "step,color,target_pool_index,original_placement_index,pick_x,pick_y,"
         "place_x,place_y,pick_yaw_deg,place_yaw_deg,raw_place_yaw_deg,"
         "yaw_equivalence_delta_deg,path_translation_mm,path_rotation_deg,"
         "path_score,place_reference_adjusted,yaw_continuity_selected\n";
  for (const RobotCommand& command : scenario.result.commands) {
    csv << (command.step_index + 1) << ","
        << PieceColorToString(command.placement.color) << ","
        << command.target_pool_index << ","
        << (command.original_placement_index + 1) << ","
        << command.pick_mm.x << "," << command.pick_mm.y << ","
        << command.place_mm.x << "," << command.place_mm.y << ","
        << command.pick_yaw_rad * kRadToDeg << ","
        << command.place_yaw_rad * kRadToDeg << ","
        << command.raw_place_yaw_rad * kRadToDeg << ","
        << command.place_yaw_equivalence_delta_rad * kRadToDeg << ","
        << command.path_translation_mm << ","
        << command.path_rotation_rad * kRadToDeg << ","
        << command.path_score << ","
        << BoolText(command.place_reference_adjusted) << ","
        << BoolText(command.yaw_continuity_selected) << "\n";
  }
}

void WriteMarkdown(const std::filesystem::path& dir,
                   const std::vector<Scenario>& scenarios) {
  std::ofstream out(dir / "README_RESULT.md");
  out << std::fixed << std::setprecision(2);
  out << "# Speed Static Angle Comparison\n\n";
  out << "This report uses the same camera frame and compares only planned TCP yaw "
         "rotation. It does not execute the robot.\n\n";
  out << "| scenario | total rotation deg | reduction percent | commands |\n";
  out << "|---|---:|---:|---:|\n";
  const double baseline_rotation = SumRotationDeg(scenarios.front().result);
  for (const Scenario& scenario : scenarios) {
    const double rotation = SumRotationDeg(scenario.result);
    out << "| " << scenario.display_name << " | " << rotation << " | "
        << PercentReduction(baseline_rotation, rotation) << " | "
        << scenario.result.commands.size() << " |\n";
  }
  out << "\nFiles:\n\n";
  out << "- `angle_static_summary.csv`: total rotation/translation/score summary.\n";
  out << "- `angle_static_report.csv`: compact report table with Chinese labels.\n";
  out << "- `angle_static_report.md`: compact report table and conclusion.\n";
  out << "- `angle_static_step_compare.csv`: per-step rotation comparison.\n";
  out << "- `*_commands.csv`: full command detail for each scenario.\n";
}

}  // namespace

class SpeedReportCompareNode {
 public:
  SpeedReportCompareNode() : nh_(), pnh_("~"), image_transport_(nh_) {}

  bool Init() {
    std::string error;
    if (!LoadConfig(pnh_, &base_config_, &error)) {
      ROS_ERROR_STREAM("failed to load config: " << error);
      return false;
    }
    pnh_.param("output_root", output_root_, output_root_);
    std::filesystem::create_directories(output_root_);
    image_sub_ = image_transport_.subscribe(
        base_config_.camera.color_image_topic, 1,
        &SpeedReportCompareNode::ImageCallback, this);
    ROS_INFO_STREAM("speed report static compare subscribed to "
                    << base_config_.camera.color_image_topic
                    << ", output_root=" << output_root_);
    return true;
  }

 private:
  void ImageCallback(const sensor_msgs::ImageConstPtr& msg) {
    if (finished_) {
      return;
    }
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception& e) {
      ROS_ERROR_STREAM("cv_bridge failed: " << e.what());
      return;
    }

    std::vector<Scenario> scenarios;
    scenarios.push_back(MakeScenario("baseline_no_equiv_no_continuity",
                                     "原始", false, false));
    scenarios.push_back(MakeScenario("equivalence_only",
                                     "只开等价角", true, false));
    scenarios.push_back(MakeScenario("continuity_only",
                                     "只开连续化", false, true));
    scenarios.push_back(MakeScenario("equivalence_plus_continuity",
                                     "等价角+连续化", true, true));

    for (Scenario& scenario : scenarios) {
      RunScenario(cv_ptr->image, &scenario);
      if (!scenario.ok ||
          scenario.result.total_targets != scenario.config.vision.expected_total_targets ||
          scenario.result.commands.empty()) {
        ROS_WARN_STREAM_THROTTLE(
            1.0, "scenario not ready: " << scenario.name
                 << ", ok=" << BoolText(scenario.ok)
                 << ", total=" << scenario.result.total_targets
                 << ", commands=" << scenario.result.commands.size()
                 << ", error=" << scenario.error);
        return;
      }
    }

    const std::filesystem::path dir =
        std::filesystem::path(output_root_) / ("angle_static_" + Stamp());
    std::filesystem::create_directories(dir);
    WriteSummary(dir, scenarios);
    WriteCompactReport(dir, scenarios);
    WriteStepCompare(dir, scenarios);
    for (const Scenario& scenario : scenarios) {
      WriteCommandDetails(dir, scenario);
    }
    WriteMarkdown(dir, scenarios);
    ROS_WARN_STREAM("saved speed static angle report: " << dir.string());
    finished_ = true;
    ros::shutdown();
  }

  Scenario MakeScenario(const std::string& name,
                        const std::string& display_name,
                        bool equivalence_enabled,
                        bool continuity_enabled) const {
    Scenario scenario;
    scenario.name = name;
    scenario.display_name = display_name;
    scenario.config = base_config_;
    ConfigureAngleScenario(&scenario.config, equivalence_enabled,
                           continuity_enabled);
    return scenario;
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_sub_;
  AppConfig base_config_;
  std::string output_root_ = "/home/lhy/xarm_ws/src/letbe/speed_report/assets";
  bool finished_ = false;
};

}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "speed_report_compare_node");
  letbe::SpeedReportCompareNode node;
  if (!node.Init()) {
    return 1;
  }
  ros::spin();
  return 0;
}
