#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <orbbec_camera/json.hpp>
#include <ros/package.h>
#include <ros/ros.h>
#include <sensor_msgs/image_encodings.h>
#include <std_srvs/Trigger.h>
#include <xarm_msgs/ClearErr.h>
#include <xarm_msgs/Move.h>
#include <xarm_msgs/RobotMsg.h>
#include <xarm_msgs/SetAxis.h>
#include <xarm_msgs/SetInt16.h>

#include "letbe/ExecutionStatus.h"
#include "letbe/calibration_config_writer.h"
#include "letbe/calibration_fit.h"
#include "letbe/calibration_session.h"
#include "letbe/circle_pick_extractor.h"
#include "letbe/execution_approval_gate.h"
#include "letbe/manual_labelme.h"
#include "letbe/pick_square_extractor.h"
#include "letbe/robot_connection.h"
#include "letbe/runtime_config.h"
#include "letbe/runtime_config_writer.h"
#include "letbe/runtime_status_json.h"
#include "letbe/simple_http_server.h"
#include "letbe/tray_grid_mvp.h"
#include "letbe/vision_pipeline.h"
#include "letbe/xarm_prepared_move.h"

namespace letbe {
namespace {

namespace fs = std::filesystem;
using calibration::CalibrationArea;
using calibration::BestPlanarFitReport;
using calibration::FitReport;
using calibration::PlanarCandidateReport;
using calibration::PlanarModel;
using calibration::PlanarPair;
using calibration::SessionPaths;
using calibration::SessionRow;

struct LogEntry {
  std::string time;
  std::string source;
  std::string level;
  std::string message;
};

struct ProcessInfo {
  std::string name;
  std::string command;
  std::atomic<pid_t> pid{-1};
  int exit_code = 0;
};

struct Selection {
  CalibrationArea area = CalibrationArea::kPick;
  std::string session_id;
  std::string label;
};

struct FitCache {
  CalibrationArea area = CalibrationArea::kPick;
  FitReport report;
  std::vector<PlanarCandidateReport> candidates;
  std::vector<double> coefficients;
  fs::path report_path;
  bool stale = true;
};

struct TrayVerificationState {
  std::uint64_t generation = 0;
  bool valid = false;
  calibration::TrayGridResult grid;
  cv::Mat captured_frame;
  int selected_x = 0;
  int selected_y = 0;
  bool safe_move_completed = false;
  int safe_x = -1;
  int safe_y = -1;
  double safe_z = 0.0;
  cv::Point2d safe_robot_xy;
};

ExecutionStatusView StatusView(const letbe::ExecutionStatus& status) {
  ExecutionStatusView view;
  view.step_index = status.step_index;
  view.segment = status.segment;
  view.carrying = status.carrying;
  view.selected_equivalent_deg = status.selected_equivalent_deg;
  view.transfer_mode = status.transfer_mode.empty()
                           ? "cartesian_fallback"
                           : status.transfer_mode;
  view.error_code = status.error_code.empty() ? "none" : status.error_code;
  view.message = status.message;
  return view;
}

std::string NowStamp() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t time = std::chrono::system_clock::to_time_t(now);
  std::tm local{};
  localtime_r(&time, &local);
  std::ostringstream out;
  out << std::put_time(&local, "%Y%m%d_%H%M%S");
  return out.str();
}

std::string IsoTime() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t time = std::chrono::system_clock::to_time_t(now);
  std::tm local{};
  localtime_r(&time, &local);
  std::ostringstream out;
  out << std::put_time(&local, "%F %T");
  return out.str();
}

std::string JsonEscape(const std::string& text) {
  std::ostringstream out;
  for (const char c : text) {
    switch (c) {
      case '\\':
        out << "\\\\";
        break;
      case '"':
        out << "\\\"";
        break;
      case '\n':
        out << "\\n";
        break;
      case '\r':
        out << "\\r";
        break;
      case '\t':
        out << "\\t";
        break;
      default:
        out << c;
        break;
    }
  }
  return out.str();
}

std::string Q(const std::string& text) {
  return "\"" + JsonEscape(text) + "\"";
}

std::string ShellQuote(const std::string& text) {
  std::ostringstream out;
  out << "'";
  for (const char c : text) {
    if (c == '\'') {
      out << "'\\''";
    } else {
      out << c;
    }
  }
  out << "'";
  return out.str();
}

std::string EnvironmentValue(const char* name) {
  const char* value = std::getenv(name);
  return value == nullptr ? "<unset>" : std::string(value);
}

std::string TrimAscii(const std::string& text) {
  std::size_t first = 0;
  while (first < text.size() &&
         std::isspace(static_cast<unsigned char>(text[first])) != 0) {
    ++first;
  }
  std::size_t last = text.size();
  while (last > first &&
         std::isspace(static_cast<unsigned char>(text[last - 1])) != 0) {
    --last;
  }
  return text.substr(first, last - first);
}

std::string BoolJson(bool value) {
  return value ? "true" : "false";
}

std::string NumJson(double value) {
  if (!std::isfinite(value)) {
    return "null";
  }
  std::ostringstream out;
  out << std::fixed << std::setprecision(6) << value;
  return out.str();
}

std::string OptNumJson(const std::optional<double>& value) {
  return value.has_value() ? NumJson(*value) : "null";
}

std::string CoefficientsJson(const std::vector<double>& coefficients) {
  std::ostringstream out;
  out << "[";
  for (std::size_t i = 0; i < coefficients.size(); ++i) {
    if (i > 0) {
      out << ",";
    }
    out << NumJson(coefficients[i]);
  }
  out << "]";
  return out.str();
}

template <typename T>
std::string NumericVectorJson(const std::vector<T>& values) {
  std::ostringstream out;
  out << "[";
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i > 0) {
      out << ",";
    }
    out << NumJson(static_cast<double>(values[i]));
  }
  out << "]";
  return out.str();
}

template <std::size_t N>
std::string NumericArrayJson(const std::array<double, N>& values,
                             std::size_t count = N) {
  std::ostringstream out;
  out << "[";
  for (std::size_t i = 0; i < count && i < N; ++i) {
    if (i > 0) {
      out << ",";
    }
    out << NumJson(values[i]);
  }
  out << "]";
  return out.str();
}

std::string StringVectorJson(const std::vector<std::string>& values) {
  std::ostringstream out;
  out << "[";
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i > 0) {
      out << ",";
    }
    out << Q(values[i]);
  }
  out << "]";
  return out.str();
}

std::string ValueTypeJson(runtime_config_writer::ValueType type) {
  switch (type) {
    case runtime_config_writer::ValueType::kBool:
      return "bool";
    case runtime_config_writer::ValueType::kInt:
      return "int";
    case runtime_config_writer::ValueType::kDouble:
      return "double";
    case runtime_config_writer::ValueType::kString:
      return "string";
    case runtime_config_writer::ValueType::kDoubleArray:
      return "double_array";
    case runtime_config_writer::ValueType::kStringArray:
      return "string_array";
  }
  return "string";
}

std::size_t HeightCoefficientCount(const HeightModel2D& model) {
  return model.type == HeightModelType::kQuadratic ? 6u : 3u;
}

std::string ApiEnvelope(bool ok,
                        const std::string& message,
                        const std::string& data_json,
                        const std::string& error_code = "") {
  std::ostringstream out;
  out << "{\"ok\":" << BoolJson(ok)
      << ",\"message\":" << Q(message)
      << ",\"data\":" << (data_json.empty() ? "{}" : data_json)
      << ",\"error_code\":" << Q(error_code) << "}";
  return out.str();
}

http::HttpResponse JsonResponse(const std::string& data_json,
                                const std::string& message = "ok") {
  http::HttpResponse response;
  response.content_type = "application/json; charset=utf-8";
  response.body = ApiEnvelope(true, message, data_json);
  return response;
}

http::HttpResponse JsonError(int status,
                             const std::string& message,
                             const std::string& error_code) {
  http::HttpResponse response;
  response.status = status;
  response.content_type = "application/json; charset=utf-8";
  response.body = ApiEnvelope(false, message, "{}", error_code);
  return response;
}

std::optional<double> ParseDouble(const std::string& text) {
  try {
    std::size_t index = 0;
    const double value = std::stod(text, &index);
    if (index == text.size() && std::isfinite(value)) {
      return value;
    }
  } catch (const std::exception&) {
  }
  return std::nullopt;
}

std::optional<int> ParseInt(const std::string& text) {
  try {
    std::size_t index = 0;
    const int value = std::stoi(text, &index);
    if (index == text.size()) {
      return value;
    }
  } catch (const std::exception&) {
  }
  return std::nullopt;
}

std::optional<std::uint64_t> ParseUint64(const std::string& text) {
  try {
    std::size_t index = 0;
    const unsigned long long value = std::stoull(text, &index);
    if (index == text.size()) {
      return static_cast<std::uint64_t>(value);
    }
  } catch (const std::exception&) {
  }
  return std::nullopt;
}

bool ParseBoolParam(const std::string& text, bool default_value) {
  if (text == "1" || text == "true" || text == "on") {
    return true;
  }
  if (text == "0" || text == "false" || text == "off") {
    return false;
  }
  return default_value;
}

std::optional<bool> ParseBoolStrict(const std::string& text) {
  if (text == "1" || text == "true" || text == "on") {
    return true;
  }
  if (text == "0" || text == "false" || text == "off") {
    return false;
  }
  return std::nullopt;
}

std::string Param(const http::HttpRequest& request,
                  const std::string& key,
                  const std::string& default_value = "") {
  const auto form_it = request.form.find(key);
  if (form_it != request.form.end()) {
    return form_it->second;
  }
  const auto query_it = request.query_params.find(key);
  if (query_it != request.query_params.end()) {
    return query_it->second;
  }
  return default_value;
}

std::string SessionJson(const std::optional<SessionPaths>& session) {
  if (!session.has_value()) {
    return "null";
  }
  return "{\"id\":" + Q(session->session_id) + ",\"root\":" +
         Q(session->root.string()) + ",\"pairs_csv\":" +
         Q(session->pairs_csv.string()) + "}";
}

std::string RowsJson(const std::vector<SessionRow>& rows) {
  std::ostringstream out;
  out << "[";
  for (std::size_t i = 0; i < rows.size(); ++i) {
    const SessionRow& row = rows[i];
    if (i > 0) {
      out << ",";
    }
    out << "{\"label\":" << Q(row.label)
        << ",\"source_x\":" << OptNumJson(row.source_x)
        << ",\"source_y\":" << OptNumJson(row.source_y)
        << ",\"robot_x\":" << OptNumJson(row.robot_x)
        << ",\"robot_y\":" << OptNumJson(row.robot_y)
        << ",\"robot_z\":" << OptNumJson(row.robot_z)
        << ",\"robot_roll\":" << OptNumJson(row.robot_roll)
        << ",\"robot_pitch\":" << OptNumJson(row.robot_pitch)
        << ",\"robot_yaw\":" << OptNumJson(row.robot_yaw)
        << ",\"pose_needs_review\":" << BoolJson(row.pose_needs_review)
        << "}";
  }
  out << "]";
  return out.str();
}

std::string ProcessJson(const ProcessInfo& process, bool running) {
  return "{\"pid\":" + std::to_string(process.pid.load()) + ",\"running\":" +
         BoolJson(running) + "}";
}

bool IsRunningPid(pid_t pid) {
  if (pid <= 0) {
    return false;
  }
  return ::kill(pid, 0) == 0;
}

std::string TransformName(CalibrationArea area) {
  return area == CalibrationArea::kPick ? "pick_transform" : "place_transform";
}

std::optional<CalibrationArea> ParseArea(const std::string& text) {
  if (text == "pick") {
    return CalibrationArea::kPick;
  }
  if (text == "place") {
    return CalibrationArea::kPlace;
  }
  return std::nullopt;
}

std::string AreaText(CalibrationArea area) {
  return area == CalibrationArea::kPick ? "pick" : "place";
}

bool ParseStartLabel(const std::string& label, std::string* prefix, int* index) {
  if (prefix == nullptr || index == nullptr || label.empty()) {
    return false;
  }
  std::size_t digit_begin = label.size();
  while (digit_begin > 0 &&
         std::isdigit(static_cast<unsigned char>(label[digit_begin - 1])) != 0) {
    --digit_begin;
  }
  if (digit_begin == label.size()) {
    return false;
  }
  const std::optional<int> parsed = ParseInt(label.substr(digit_begin));
  if (!parsed.has_value() || *parsed <= 0) {
    return false;
  }
  *prefix = label.substr(0, digit_begin);
  *index = *parsed;
  return true;
}

class CalibrationUiNode {
 public:
  CalibrationUiNode()
      : nh_(), pnh_("~"), image_transport_(nh_) {}

  bool Init() {
    std::string error;
    if (!LoadConfig(pnh_, &config_, &error)) {
      ROS_ERROR_STREAM("failed to load app config: " << error);
      return false;
    }

    const std::string package_root = ros::package::getPath("letbe");
    if (package_root.empty()) {
      ROS_ERROR("cannot resolve the letbe package path");
      return false;
    }

    pnh_.param("workspace_root", workspace_root_, std::string());
    pnh_.param("web_root", web_root_,
               (fs::path(package_root) / "web/calibration_ui").string());
    pnh_.param("bd_rect_root", bd_rect_root_,
               (fs::path(package_root) / "bd/runtime/bd_rect").string());
    pnh_.param("app_config_path", app_config_path_,
               (fs::path(package_root) / "config/app.yaml").string());
    pnh_.param("http_port", http_port_, 8088);

    if (!workspace_root_.empty()) {
      ROS_WARN_STREAM(
          "workspace_root is ignored; ROS child processes inherit the "
          "calibration UI environment (requested="
          << workspace_root_ << ")");
    }
    ROS_INFO_STREAM("calibration UI ROS provenance: letbe="
                    << package_root
                    << ", ROS_PACKAGE_PATH="
                    << EnvironmentValue("ROS_PACKAGE_PATH"));

    camera_.name = "camera";
    rectified_.name = "rectified";
    xarm_.name = "xarm";
    runtime_.name = "runtime";

    move_client_ =
        nh_.serviceClient<xarm_msgs::Move>(config_.move_service.move_line_service);
    go_home_client_ = nh_.serviceClient<xarm_msgs::Move>(
        config_.move_service.go_home_service);
    authorize_execution_client_ =
        nh_.serviceClient<std_srvs::Trigger>("/letbe/authorize_execution");
    clear_err_client_ = nh_.serviceClient<xarm_msgs::ClearErr>(
        config_.move_service.clear_err_service);
    motion_ctrl_client_ = nh_.serviceClient<xarm_msgs::SetAxis>(
        config_.move_service.motion_ctrl_service);
    set_mode_client_ = nh_.serviceClient<xarm_msgs::SetInt16>(
        config_.move_service.set_mode_service);
    set_state_client_ = nh_.serviceClient<xarm_msgs::SetInt16>(
        config_.move_service.set_state_service);
    image_sub_ = image_transport_.subscribe(
        config_.camera.color_image_topic, 1, &CalibrationUiNode::ImageCallback, this);
    annotated_sub_ = image_transport_.subscribe(
        "/letbe/vision/annotated", 1,
        &CalibrationUiNode::AnnotatedImageCallback, this);
    xarm_state_sub_ = nh_.subscribe(config_.move_service.pose_topic, 1,
                                    &CalibrationUiNode::XarmStateCallback, this);
    planning_status_sub_ = nh_.subscribe(
        "/letbe/planning_status", 10,
        &CalibrationUiNode::PlanningStatusCallback, this);
    execution_status_sub_ = nh_.subscribe(
        "/letbe/execution_status", 10,
        &CalibrationUiNode::ExecutionStatusCallback, this);

    if (!server_.Start(http_port_,
                       [this](const http::HttpRequest& request) {
                         return HandleHttp(request);
                       },
                       &error)) {
      ROS_ERROR_STREAM("failed to start HTTP server: " << error);
      return false;
    }

    AddLog("system", "info", "calibration UI available at http://localhost:" +
                                std::to_string(http_port_));
    ROS_INFO_STREAM("calibration UI: http://localhost:" << http_port_);
    return true;
  }

  void Spin() {
    ros::AsyncSpinner spinner(2);
    spinner.start();
    ros::waitForShutdown();
    server_.Stop();
    StopProcess(&camera_);
    StopProcess(&rectified_);
    StopProcess(&xarm_);
    StopProcess(&runtime_);
  }

 private:
  void ImageCallback(const sensor_msgs::ImageConstPtr& msg) {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception& e) {
      AddLog("image", "error", e.what());
      return;
    }
    cv::Mat frame = cv_ptr->image.clone();
    if (config_.vision.mirror_image) {
      cv::flip(frame, frame, 1);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    latest_frame_ = frame;
    latest_frame_time_ = ros::Time::now();
    ++latest_frame_sequence_;
    fresh_frame_ready_.notify_all();
    if (circle_capture_active_ &&
        circle_capture_frames_.size() < kCircleFrameCount) {
      circle_capture_frames_.push_back(frame.clone());
      if (circle_capture_frames_.size() == kCircleFrameCount) {
        circle_frames_ready_.notify_all();
      }
    }
  }

  void AnnotatedImageCallback(const sensor_msgs::ImageConstPtr& msg) {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception& e) {
      AddLog("runtime_image", "error", e.what());
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    latest_debug_ = cv_ptr->image.clone();
  }

  void XarmStateCallback(const xarm_msgs::RobotMsg::ConstPtr& msg) {
    if (msg->pose.size() < 6) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    for (int i = 0; i < 6; ++i) {
      latest_pose_[static_cast<std::size_t>(i)] = msg->pose[static_cast<std::size_t>(i)];
    }
    if (msg->angle.size() >= 6) {
      for (int i = 0; i < 6; ++i) {
        latest_joint_angles_[static_cast<std::size_t>(i)] =
            msg->angle[static_cast<std::size_t>(i)];
      }
      have_joint_angles_ = true;
      latest_robot_state_.available = true;
      latest_robot_state_.joints = latest_joint_angles_;
    }
    latest_robot_state_.pose = latest_pose_;
    latest_robot_state_.state = msg->state;
    latest_robot_state_.error = msg->err;
    latest_robot_state_.received_at_sec = ros::WallTime::now().toSec();
    latest_pose_time_ = ros::Time::now();
    have_pose_ = true;
    ++xarm_feedback_generation_;
    xarm_connection_.OnFeedback(xarm_feedback_generation_,
                                ros::WallTime::now().toSec());
    xarm_feedback_ready_.notify_all();
  }

  void PlanningStatusCallback(
      const letbe::ExecutionStatus::ConstPtr& status) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_planning_status_ = StatusView(*status);
    // A new planner event begins a newer step/status epoch. Do not let a
    // terminal executor message from the previous step mask it in the UI.
    latest_execution_status_ = ExecutionStatusView{};
  }

  void ExecutionStatusCallback(
      const letbe::ExecutionStatus::ConstPtr& status) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_execution_status_ = StatusView(*status);
  }

  void AddLog(const std::string& source,
              const std::string& level,
              const std::string& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    logs_.push_back(LogEntry{IsoTime(), source, level, message});
    if (logs_.size() > 300) {
      logs_.erase(logs_.begin(), logs_.begin() + static_cast<long>(logs_.size() - 300));
    }
  }

  http::HttpResponse HandleHttp(const http::HttpRequest& request) {
    if (request.path == "/" || request.path == "/index.html") {
      return ServeFile("index.html");
    }
    if (request.path == "/app.js") {
      return ServeFile("app.js");
    }
    if (request.path == "/run.html") {
      return ServeFile("run.html");
    }
    if (request.path == "/run.js") {
      return ServeFile("run.js");
    }
    if (request.path == "/styles.css") {
      return ServeFile("styles.css");
    }
    if (request.path == "/pick_preview.html") {
      return ServeFile("pick_preview.html");
    }

    if (request.path == "/api/status") return HandleStatus();
    if (request.path == "/api/logs") return HandleLogs();
    if (request.path == "/api/run/status") return HandleRunStatus();
    if (request.path == "/api/run/config") return HandleRunConfig();
    if (request.path == "/api/image/latest.jpg") return HandleLatestImage();
    if (request.path == "/api/image/debug.jpg") return HandleDebugImage();
    if (request.path == "/api/image/pick-preview.jpg") {
      return HandlePickPreviewImage();
    }
    if (request.method == "POST" &&
        request.path == "/api/manual-annotations/save") {
      return HandleManualAnnotationsSave(request);
    }
    if (request.method == "POST" &&
        request.path == "/api/manual-annotations/export-labelme-draft") {
      return HandleExportLabelmeDraft(0);
    }
    if (request.method == "POST" &&
        request.path ==
            "/api/manual-annotations/export-labelme-draft-advanced") {
      const auto total = ParseInt(Param(request, "advanced_expected_total", ""));
      if (!total.has_value() || *total < 1 || *total > 35) {
        return JsonError(400, "进阶目标数量必须是 1 到 35",
                         "bad_advanced_total");
      }
      if (TrimAscii(Param(request, "advanced_color_order", "")).empty()) {
        return JsonError(400, "进阶颜色顺序不能为空", "bad_advanced_order");
      }
      return HandleExportLabelmeDraft(*total);
    }
    if (request.method == "POST" &&
        request.path == "/api/manual-annotations/open-labelme") {
      return HandleOpenLabelme(request);
    }
    if (request.method == "POST" &&
        request.path == "/api/manual-annotations/load-labelme-result") {
      return HandleLoadLabelmeResult(request);
    }

    if (request.method == "POST" && request.path == "/api/process/camera/start") {
      return HandleStartCamera(request);
    }
    if (request.method == "POST" && request.path == "/api/process/camera/stop") {
      return HandleStopCamera();
    }
    if (request.method == "POST" && request.path == "/api/process/rectified/start") {
      return HandleStartRectified();
    }
    if (request.method == "POST" && request.path == "/api/process/rectified/stop") {
      return HandleStopProcess(&rectified_);
    }
    if (request.method == "POST" && request.path == "/api/process/xarm/start") {
      return HandleStartXarm(request);
    }
    if (request.method == "POST" && request.path == "/api/process/xarm/stop") {
      return HandleStopXarm();
    }
    if (request.method == "POST" &&
        request.path == "/api/robot/confirm-calibration") {
      return HandleConfirmRobotCalibration();
    }

    if (request.method == "POST" && request.path == "/api/session/pick/create") {
      return HandleCreateSession(CalibrationArea::kPick);
    }
    if (request.method == "POST" && request.path == "/api/session/place/create") {
      return HandleCreateSession(CalibrationArea::kPlace);
    }
    if (request.method == "POST" && request.path == "/api/place/init-template") {
      return HandleInitPlaceTemplate(request);
    }
    if (request.path == "/api/pairs/pick") return HandlePairs(CalibrationArea::kPick);
    if (request.path == "/api/pairs/place") return HandlePairs(CalibrationArea::kPlace);
    if (request.method == "POST" && request.path == "/api/pairs/place/upsert-source") {
      return HandleUpsertPlaceSource(request);
    }
    if (request.method == "POST" && request.path == "/api/selection/set") {
      return HandleSetSelection(request);
    }
    if (request.method == "POST" && request.path == "/api/pick/capture") {
      return HandlePickCapture(request);
    }
    if (request.method == "POST" && request.path == "/api/pick/preview") {
      return HandlePickSquarePreview(request);
    }
    if (request.method == "POST" &&
        request.path ==
            "/api/manual-annotations/export-labelme-draft-pick-square") {
      return HandleExportPickSquareDraft(request);
    }
    if (request.method == "POST" &&
        request.path ==
            "/api/manual-annotations/load-labelme-result-pick-square") {
      return HandleLoadPickSquareResult(request);
    }
    if (request.method == "POST" &&
        request.path ==
            "/api/manual-annotations/review-labelme-result-pick-square") {
      return HandleReviewPickSquareResult(request);
    }
    if (request.method == "POST" &&
        request.path == "/api/manual-annotations/export-tray-corners") {
      return HandleExportTrayCorners(request);
    }
    if (request.method == "POST" &&
        request.path == "/api/manual-annotations/load-tray-corners") {
      return HandleLoadTrayCorners(request);
    }

    if (request.method == "POST" && request.path == "/api/robot/move-selected") {
      return HandleMoveSelected(request);
    }
    if (request.method == "POST" && request.path == "/api/robot/move-standby") {
      return HandleMoveStandby();
    }
    if (request.method == "POST" && request.path == "/api/robot/go-home") {
      return HandleGoHome();
    }
    if (request.method == "POST" && request.path == "/api/robot/write-current-pose") {
      return HandleWriteCurrentPose(request);
    }
    if (request.method == "POST" && request.path == "/api/tray-verify/capture") {
      return HandleTrayVerifyCapture();
    }
    if (request.method == "POST" && request.path == "/api/tray-verify/select") {
      return HandleTrayVerifySelect(request);
    }
    if (request.method == "POST" && request.path == "/api/tray-verify/move-safe") {
      return HandleTrayVerifyMoveSafe(request);
    }
    if (request.method == "POST" && request.path == "/api/tray-verify/descend") {
      return HandleTrayVerifyDescend(request);
    }

    if (request.method == "POST" && request.path == "/api/fit/pick") {
      return HandleFit(CalibrationArea::kPick, request);
    }
    if (request.method == "POST" && request.path == "/api/fit/place") {
      return HandleFit(CalibrationArea::kPlace, request);
    }
    if (request.method == "POST" && request.path == "/api/config/write-transform") {
      return HandleWriteConfig(request);
    }
    if (request.method == "POST" && request.path == "/api/run/config/save") {
      return HandleRunConfigSave(request);
    }
    if (request.method == "POST" && request.path == "/api/run/required/start") {
      return HandleRunStart(request, "required");
    }
    if (request.method == "POST" &&
        request.path == "/api/run/manual-required/start") {
      return HandleRunStart(request, "manual_required");
    }
    if (request.method == "POST" &&
        request.path == "/api/run/manual-advanced/start") {
      return HandleRunStart(request, "manual_advanced");
    }
    if (request.method == "POST" && request.path == "/api/run/advanced/start") {
      return HandleRunStart(request, "advanced");
    }
    if (request.method == "POST" && request.path == "/api/run/execute") {
      return HandleAuthorizeExecution();
    }
    if (request.method == "POST" && request.path == "/api/run/vision-check/start") {
      return HandleRunStart(request, "vision_check");
    }
    if (request.method == "POST" && request.path == "/api/run/stop") {
      return HandleStopProcess(&runtime_);
    }

    return JsonError(404, "not found: " + request.path, "not_found");
  }

  http::HttpResponse ServeFile(const std::string& relative) {
    const fs::path path = fs::path(web_root_) / relative;
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) {
      return JsonError(404, "file not found: " + relative, "file_not_found");
    }
    http::HttpResponse response;
    response.content_type = http::GuessMimeType(path.string());
    response.body.assign(std::istreambuf_iterator<char>(input),
                         std::istreambuf_iterator<char>());
    response.headers["Cache-Control"] = "no-store";
    return response;
  }

  http::HttpResponse HandleStatus() {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool xarm_running = IsRunningPid(xarm_.pid);
    const RobotConnectionSnapshot connection = xarm_connection_.Snapshot(
        ros::WallTime::now().toSec(), xarm_running,
        config_.robot.connect_timeout_sec, config_.robot.state_freshness_sec);
    const double pose_age =
        have_pose_ ? (ros::Time::now() - latest_pose_time_).toSec() : 999999.0;
    RuntimeStatusSnapshot runtime_snapshot;
    runtime_snapshot.connection = connection;
    runtime_snapshot.robot = latest_robot_state_;
    runtime_snapshot.planning = latest_planning_status_;
    runtime_snapshot.execution = latest_execution_status_;
    std::ostringstream out;
    out << "{\"processes\":{"
        << "\"camera\":" << ProcessJson(camera_, IsRunningPid(camera_.pid)) << ","
        << "\"rectified\":" << ProcessJson(rectified_, IsRunningPid(rectified_.pid)) << ","
        << "\"xarm\":" << ProcessJson(xarm_, xarm_running) << "},"
        << "\"sessions\":{\"pick\":" << SessionJson(pick_session_)
        << ",\"place\":" << SessionJson(place_session_) << "},"
        << "\"selection\":{\"area\":" << Q(AreaText(selection_.area))
        << ",\"session_id\":" << Q(selection_.session_id)
        << ",\"label\":" << Q(selection_.label) << "},"
        << "\"image\":{\"topic\":" << Q(config_.camera.color_image_topic)
        << ",\"has_frame\":" << BoolJson(!latest_frame_.empty())
        << ",\"stamp\":" << NumJson(latest_frame_time_.toSec()) << "},"
        << "\"robot\":{\"pose_topic\":" << Q(config_.move_service.pose_topic)
        << ",\"connection_state\":" << Q(ToCString(connection.phase))
        << ",\"requested_ip\":" << Q(connection.requested_ip)
        << ",\"feedback_fresh\":" << BoolJson(connection.feedback_fresh)
        << ",\"feedback_generation\":" << connection.feedback_generation
        << ",\"calibration_confirmed\":"
        << BoolJson(connection.calibration_confirmed)
        << ",\"has_pose\":" << BoolJson(have_pose_)
        << ",\"pose_age_sec\":" << NumJson(pose_age)
        << ",\"pose\":[" << NumJson(latest_pose_[0]) << "," << NumJson(latest_pose_[1])
        << "," << NumJson(latest_pose_[2]) << "," << NumJson(latest_pose_[3])
        << "," << NumJson(latest_pose_[4]) << "," << NumJson(latest_pose_[5])
        << "],\"has_joint_angles\":" << BoolJson(have_joint_angles_)
        << ",\"joint_angles\":[" << NumJson(latest_joint_angles_[0]) << ","
        << NumJson(latest_joint_angles_[1]) << ","
        << NumJson(latest_joint_angles_[2]) << ","
        << NumJson(latest_joint_angles_[3]) << ","
        << NumJson(latest_joint_angles_[4]) << ","
        << NumJson(latest_joint_angles_[5]) << "]},"
        << "\"fit\":{\"pick_stale\":"
        << BoolJson(!pick_fit_.has_value() || pick_fit_->stale)
        << ",\"place_stale\":"
        << BoolJson(!place_fit_.has_value() || place_fit_->stale) << "},"
        << "\"tray_verification\":{\"generation\":"
        << tray_verification_.generation
        << ",\"valid\":" << BoolJson(tray_verification_.valid)
        << ",\"points\":" << tray_verification_.grid.points.size()
        << ",\"status\":" << Q(tray_verification_.grid.status)
        << ",\"selected\":[" << tray_verification_.selected_x << ","
        << tray_verification_.selected_y << "]"
        << ",\"safe_move_completed\":"
        << BoolJson(tray_verification_.safe_move_completed) << "},"
        << "\"defaults\":{\"robot_ip\":" << Q(config_.robot.ip_address)
        << ",\"safe_z\":"
        << NumJson(config_.move_service.up_height_mm +
                   std::max(EvaluateHeightModel(config_.move_service.pick_z_model,
                                                300.0, 0.0),
                            EvaluateHeightModel(config_.move_service.place_z_model,
                                                300.0, 0.0)))
        << "},\"runtime_state\":"
        << BuildRuntimeStatusJson(runtime_snapshot) << "}";
    return JsonResponse(out.str());
  }

  http::HttpResponse HandleLogs() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::ostringstream out;
    out << "{\"logs\":[";
    for (std::size_t i = 0; i < logs_.size(); ++i) {
      if (i > 0) {
        out << ",";
      }
      out << "{\"time\":" << Q(logs_[i].time)
          << ",\"source\":" << Q(logs_[i].source)
          << ",\"level\":" << Q(logs_[i].level)
          << ",\"message\":" << Q(logs_[i].message) << "}";
    }
    out << "]}";
    return JsonResponse(out.str());
  }

  http::HttpResponse HandleLatestImage() {
    cv::Mat frame;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!latest_frame_.empty()) {
        frame = latest_frame_.clone();
      }
    }
    if (frame.empty()) {
      return JsonError(404, "no image frame yet", "no_image");
    }
    return JpegResponse(frame);
  }

  http::HttpResponse HandleDebugImage() {
    cv::Mat frame;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!latest_debug_.empty()) {
        frame = latest_debug_.clone();
      }
    }
    if (frame.empty()) {
      return JsonError(404, "no debug image yet", "no_debug_image");
    }
    return JpegResponse(frame);
  }

  // Dedicated full-resolution pick-square recognition image, kept separate from
  // latest_debug_ so the "看识别图" pop-up window stays stable even if other
  // calibration actions overwrite the shared debug frame.
  http::HttpResponse HandlePickPreviewImage() {
    cv::Mat frame;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!latest_pick_preview_.empty()) {
        frame = latest_pick_preview_.clone();
      }
    }
    if (frame.empty()) {
      return JsonError(404, "no pick preview yet", "no_pick_preview");
    }
    return JpegResponse(frame);
  }

  http::HttpResponse JpegResponse(const cv::Mat& image) {
    std::vector<unsigned char> encoded;
    if (!cv::imencode(".jpg", image, encoded)) {
      return JsonError(500, "failed to encode image", "image_encode_failed");
    }
    http::HttpResponse response;
    response.content_type = "image/jpeg";
    response.body.assign(reinterpret_cast<const char*>(encoded.data()), encoded.size());
    response.headers["Cache-Control"] = "no-store";
    return response;
  }

  http::HttpResponse HandleManualAnnotationsSave(
      const http::HttpRequest& request) {
    const std::string basename = Param(request, "basename", "");
    const std::string labelme_json = Param(request, "labelme_json", "");
    if (labelme_json.empty()) {
      return JsonError(400, "人工标注 JSON 不能为空", "empty_annotation");
    }
    if (labelme_json.size() > 2 * 1024 * 1024) {
      return JsonError(400, "人工标注 JSON 过大", "annotation_too_large");
    }

    std::string safe_basename =
        basename.empty() ? "manual_" + NowStamp() : basename;
    for (char& c : safe_basename) {
      if (!std::isalnum(static_cast<unsigned char>(c)) && c != '_' && c != '-') {
        c = '_';
      }
    }
    if (safe_basename.empty()) {
      safe_basename = "manual_" + NowStamp();
    }

    cv::Mat frame;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!latest_frame_.empty()) {
        frame = latest_frame_.clone();
      }
    }
    if (frame.empty()) {
      return JsonError(409, "当前没有可保存的去畸变图", "no_image");
    }

    const fs::path root = fs::path("/tmp/letbe_manual_annotations");
    std::error_code ec;
    fs::create_directories(root, ec);
    if (ec) {
      return JsonError(500, "创建人工标注目录失败: " + ec.message(),
                       "mkdir_failed");
    }

    const fs::path image_path = root / (safe_basename + ".png");
    const fs::path json_path = root / (safe_basename + ".json");
    if (!cv::imwrite(image_path.string(), frame)) {
      return JsonError(500, "保存人工标注图片失败", "image_save_failed");
    }
    std::ofstream output(json_path);
    if (!output.is_open()) {
      return JsonError(500, "保存人工标注 JSON 失败", "json_save_failed");
    }
    output << labelme_json << "\n";
    output.close();

    AddLog("manual", "info",
           "saved manual annotation " + json_path.string());
    std::ostringstream data;
    data << "{\"basename\":" << Q(safe_basename)
         << ",\"image_path\":" << Q(image_path.string())
         << ",\"json_path\":" << Q(json_path.string()) << "}";
    return JsonResponse(data.str(), "manual annotation saved");
  }

  fs::path ManualDraftRoot() const {
    return fs::path("/tmp/letbe_labelme_drafts");
  }

  bool ResolveManualDraftJson(const std::string& json_path_text,
                              fs::path* json_path,
                              std::string* error) const {
    if (json_path_text.empty()) {
      if (error != nullptr) {
        *error = "json_path 不能为空";
      }
      return false;
    }
    std::error_code ec;
    const fs::path root = fs::weakly_canonical(ManualDraftRoot(), ec);
    if (ec) {
      if (error != nullptr) {
        *error = "LabelMe 草稿目录不可访问: " + ec.message();
      }
      return false;
    }
    const fs::path resolved = fs::weakly_canonical(json_path_text, ec);
    if (ec || !fs::exists(resolved)) {
      if (error != nullptr) {
        *error = "LabelMe JSON 不存在";
      }
      return false;
    }
    const std::string root_text = root.string();
    const std::string path_text = resolved.string();
    if (path_text.rfind(root_text + "/", 0) != 0) {
      if (error != nullptr) {
        *error = "只能使用导出的 LabelMe 草稿目录内文件";
      }
      return false;
    }
    if (resolved.extension() != ".json") {
      if (error != nullptr) {
        *error = "LabelMe 路径必须是 .json 文件";
      }
      return false;
    }
    if (json_path != nullptr) {
      *json_path = resolved;
    }
    return true;
  }

  std::string WarningsJson(const std::vector<std::string>& warnings) const {
    std::ostringstream out;
    out << "[";
    for (size_t i = 0; i < warnings.size(); ++i) {
      if (i > 0) {
        out << ",";
      }
      out << Q(warnings[i]);
    }
    out << "]";
    return out.str();
  }

  std::string RotatedRectLabelmePointsJson(const cv::RotatedRect& rect) const {
    cv::Point2f points[4];
    rect.points(points);
    std::ostringstream out;
    out << "[";
    for (int i = 0; i < 4; ++i) {
      if (i > 0) {
        out << ",";
      }
      out << "[" << NumJson(points[i].x) << "," << NumJson(points[i].y)
          << "]";
    }
    out << "]";
    return out.str();
  }

  std::string LabelmePointsJson(
      const std::vector<cv::Point2d>& points) const {
    std::ostringstream out;
    out << "[";
    for (std::size_t i = 0; i < points.size(); ++i) {
      if (i > 0) {
        out << ",";
      }
      out << "[" << NumJson(points[i].x) << "," << NumJson(points[i].y)
          << "]";
    }
    out << "]";
    return out.str();
  }

  // Export the refined top-face mask silhouette as a LabelMe polygon whenever
  // the automatic refinement succeeded, falling back to the coarse rotated
  // rectangle otherwise.  Coded pieces are non-convex tetrominoes, so their
  // real edge polygon (with the notch) is what lets a human -- and the manual
  // decode path -- judge the in-plane orientation.
  std::vector<cv::Point2d> TopFaceLabelmePoints(const Target& target) const {
    if (target.top_face.success && !target.top_face.refined_mask_roi.empty()) {
      std::vector<std::vector<cv::Point>> contours;
      cv::findContours(target.top_face.refined_mask_roi.clone(), contours,
                       cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
      const auto largest = std::max_element(
          contours.begin(), contours.end(),
          [](const std::vector<cv::Point>& lhs,
             const std::vector<cv::Point>& rhs) {
            return cv::contourArea(lhs) < cv::contourArea(rhs);
          });
      if (largest != contours.end() && largest->size() >= 3) {
        std::vector<cv::Point> approx;
        // Keep the silhouette compact (<= 16 vertices).  If the outline is
        // still too detailed, coarsen the epsilon rather than truncating the
        // point list, so the polygon stays a coherent closed shape.
        double epsilon = 0.01 * cv::arcLength(*largest, true);
        for (int attempt = 0; attempt < 8; ++attempt) {
          cv::approxPolyDP(*largest, approx, epsilon, true);
          if (approx.size() >= 3 &&
              (approx.size() <= 16 || attempt == 7)) {
            break;
          }
          epsilon *= 1.5;
        }
        if (approx.size() >= 3) {
          std::vector<cv::Point2d> points;
          points.reserve(approx.size());
          for (std::size_t i = 0; i < approx.size(); ++i) {
            points.emplace_back(approx[i].x + target.top_face.roi.x,
                                approx[i].y + target.top_face.roi.y);
          }
          return points;
        }
      }
    }
    cv::Point2f rect_points[4];
    target.rect.points(rect_points);
    std::vector<cv::Point2d> points;
    points.reserve(4);
    for (const cv::Point2f& point : rect_points) {
      points.emplace_back(point.x, point.y);
    }
    return points;
  }

  std::string TopFaceLabelmePointsJson(const Target& target) const {
    return LabelmePointsJson(TopFaceLabelmePoints(target));
  }

  std::string LabelmeDraftJson(const VisionResult& result,
                               const std::string& image_name,
                               int expected_total) const {
    std::ostringstream out;
    out << "{\n"
        << "  \"version\": \"5.5.0\",\n"
        << "  \"flags\": {},\n"
        << "  \"shapes\": [\n";
    bool first = true;
    int index = 0;
    for (PieceColor color : ManagedPieceColors()) {
      const auto it = result.targets_by_color.find(color);
      if (it == result.targets_by_color.end()) {
        continue;
      }
      for (const Target& target : it->second) {
        if (target.rect.size.width <= 0.0 || target.rect.size.height <= 0.0) {
          continue;
        }
        if (!first) {
          out << ",\n";
        }
        first = false;
        const std::string color_name = PieceColorToString(color);
        const std::vector<cv::Point2d> labelme_points =
            TopFaceLabelmePoints(target);
        std::ostringstream description;
        description << "letbe_auto_draft index=" << index
                    << " top_face="
                    << (target.top_face.success ? "refined"
                                                : "coarse_or_legacy")
                    << " letbe_raw=" << target.raw_status_code
                    << " letbe_status=" << target.status_code
                    << " letbe_updown="
                    << (target.updown ? "true" : "false")
                    << " letbe_rect_angle=" << target.rect.angle
                    << " letbe_yaw_rad=" << target.yaw
                    << " letbe_pick_x=" << target.pick_point.x
                    << " letbe_pick_y=" << target.pick_point.y
                    << " letbe_points_hash="
                    << ManualTargetPolygonHash(labelme_points);
        out << "    {\n"
            << "      \"label\": " << Q(color_name) << ",\n"
            << "      \"points\": " << LabelmePointsJson(labelme_points)
            << ",\n"
            << "      \"group_id\": null,\n"
            << "      \"description\": " << Q(description.str()) << ",\n"
            << "      \"shape_type\": \"polygon\",\n"
            << "      \"flags\": {}\n"
            << "    }";
        ++index;
      }
    }
    out << "\n  ],\n"
        << "  \"imagePath\": " << Q(image_name) << ",\n"
        << "  \"imageData\": null,\n"
        << "  \"imageHeight\": " << result.working_image.rows << ",\n"
        << "  \"imageWidth\": " << result.working_image.cols << ",\n"
        << "  \"letbe_expected_total\": " << expected_total << "\n"
        << "}\n";
    return out.str();
  }

  // Pick-square LabelMe draft: one polygon per detected square, using the
  // refined (or coarse) frame corners.  The tail keeps the same
  // letbe_expected_total field and the imageWidth line keeps its trailing
  // comma so the JSON stays valid.
  std::string PickSquareLabelmeDraftJson(
      const calibration::PickExtractionResult& result,
      const std::string& image_name,
      int expected_total) const {
    std::ostringstream out;
    out << "{\n  \"version\": \"5.5.0\",\n  \"flags\": {},\n  \"shapes\": [\n";
    bool first = true;
    int index = 0;
    for (const calibration::PickDetection& detection : result.detections) {
      const std::vector<cv::Point2f>& corners =
          !detection.top_corners.empty() ? detection.top_corners
                                         : detection.coarse_corners;
      if (corners.size() < 3) {
        continue;
      }
      if (!first) {
        out << ",\n";
      }
      first = false;
      std::ostringstream description;
      description << "letbe_pick_square index=" << index;
      out << "    {\n"
          << "      \"label\": " << Q(detection.label) << ",\n"
          << "      \"points\": [";
      for (std::size_t i = 0; i < corners.size(); ++i) {
        if (i > 0) {
          out << ",";
        }
        out << "[" << NumJson(corners[i].x) << "," << NumJson(corners[i].y)
            << "]";
      }
      out << "],\n"
          << "      \"group_id\": null,\n"
          << "      \"description\": " << Q(description.str()) << ",\n"
          << "      \"shape_type\": \"polygon\",\n"
          << "      \"flags\": {}\n"
          << "    }";
      ++index;
    }
    out << "\n  ],\n"
        << "  \"imagePath\": " << Q(image_name) << ",\n"
        << "  \"imageData\": null,\n"
        << "  \"imageHeight\": " << result.debug_image.rows << ",\n"
        << "  \"imageWidth\": " << result.debug_image.cols << ",\n"
        << "  \"letbe_expected_total\": " << expected_total << "\n"
        << "}\n";
    return out.str();
  }

  // Export a LabelMe draft. expected_total_override == 0 exports the required
  // draft (vision.expected_total_targets, i.e. 35); a positive value exports an
  // advanced draft whose vision gate is judged against that target count, so
  // the exported shapes match how many blocks are actually placed.
  http::HttpResponse HandleExportLabelmeDraft(int expected_total_override) {
    cv::Mat frame;
    AppConfig draft_config;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!latest_frame_.empty()) {
        frame = latest_frame_.clone();
      }
      draft_config = config_;
    }
    if (frame.empty()) {
      return JsonError(409, "当前没有可导出的去畸变图", "no_image");
    }

    // latest_frame_ has already passed through ImageCallback's optional mirror,
    // so disable a second mirror in VisionPipeline to keep LabelMe shapes aligned
    // with the exported clean image.
    draft_config.vision.mirror_image = false;
    if (expected_total_override > 0) {
      draft_config.vision.expected_total_targets = expected_total_override;
    }

    VisionPipeline pipeline(draft_config);
    std::string error;
    VisionResult result;
    if (!pipeline.ProcessDetectionsOnly(frame, &result, &error)) {
      return JsonError(500, "视觉管线处理失败: " + error,
                       "vision_process_failed");
    }

    const fs::path root = ManualDraftRoot();
    std::error_code ec;
    fs::create_directories(root, ec);
    if (ec) {
      return JsonError(500, "创建 LabelMe 草稿目录失败: " + ec.message(),
                       "mkdir_failed");
    }

    const std::string basename =
        expected_total_override > 0
            ? "labelme_adv_draft_" + NowStamp()
            : "labelme_draft_" + NowStamp();
    const std::string image_name = basename + ".png";
    const fs::path image_path = root / image_name;
    const fs::path debug_path = root / (basename + "_debug.png");
    const fs::path json_path = root / (basename + ".json");

    if (!cv::imwrite(image_path.string(), frame)) {
      return JsonError(500, "保存 LabelMe clean 图片失败", "image_save_failed");
    }
    if (!result.annotated.empty()) {
      cv::imwrite(debug_path.string(), result.annotated);
      std::lock_guard<std::mutex> lock(mutex_);
      latest_debug_ = result.annotated.clone();
    }

    std::ofstream json_output(json_path);
    if (!json_output.is_open()) {
      return JsonError(500, "保存 LabelMe JSON 失败", "json_save_failed");
    }
    json_output << LabelmeDraftJson(result, image_name,
                                    draft_config.vision.expected_total_targets);
    json_output.close();

    AddLog("manual", "info",
           "exported LabelMe draft " + json_path.string() +
               " targets=" + std::to_string(result.total_targets));
    std::ostringstream data;
    data << "{\"basename\":" << Q(basename)
         << ",\"image_path\":" << Q(image_path.string())
         << ",\"json_path\":" << Q(json_path.string())
         << ",\"debug_path\":" << Q(debug_path.string())
         << ",\"target_count\":" << result.total_targets
         << ",\"expected_count\":" << draft_config.vision.expected_total_targets
         << ",\"gate_ready\":" << BoolJson(result.gate.ready)
         << ",\"gate_reason\":" << Q(result.gate.block_reason) << "}";
    return JsonResponse(data.str(), "LabelMe draft exported");
  }

  http::HttpResponse HandleOpenLabelme(const http::HttpRequest& request) {
    const std::string json_path_text = Param(request, "json_path", "");
    fs::path json_path;
    std::string error;
    if (!ResolveManualDraftJson(json_path_text, &json_path, &error)) {
      return JsonError(400, error, "bad_labelme_path");
    }
    const std::string path_text = json_path.string();

    const pid_t pid = ::fork();
    if (pid < 0) {
      return JsonError(500, "启动 LabelMe 失败: fork failed", "fork_failed");
    }
    if (pid == 0) {
      ::setsid();
      ::execlp("labelme", "labelme", path_text.c_str(),
               static_cast<char*>(nullptr));
      _exit(127);
    }
    AddLog("manual", "info", "requested LabelMe open for " + path_text);
    return JsonResponse("{\"pid\":" + std::to_string(pid) + "}",
                        "LabelMe open requested");
  }

  http::HttpResponse HandleLoadLabelmeResult(
      const http::HttpRequest& request) {
    const std::string json_path_text = Param(request, "json_path", "");
    fs::path json_path;
    std::string error;
    if (!ResolveManualDraftJson(json_path_text, &json_path, &error)) {
      return JsonError(400, error, "bad_labelme_path");
    }

    AppConfig manual_config;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      manual_config = config_;
    }
    manual_config.vision.mirror_image = false;

    ManualLabelmeResult manual_result;
    if (!LoadManualLabelmeTargets(json_path.string(), manual_config,
                                  &manual_result, &error)) {
      return JsonError(400, "读取 LabelMe 修正结果失败: " + error,
                       "labelme_parse_failed");
    }

    fs::path image_path = json_path;
    image_path.replace_extension(".png");
    cv::Mat preview = cv::imread(image_path.string(), cv::IMREAD_COLOR);
    if (preview.empty()) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!latest_frame_.empty()) {
        preview = latest_frame_.clone();
      }
    }
    const int expected_total = ManualLabelmeExpectedTotal(
        json_path.string(), manual_config.vision.expected_total_targets);
    fs::path debug_path = json_path;
    debug_path.replace_extension("");
    debug_path = debug_path.string() + "_manual_debug.png";
    if (!preview.empty()) {
      DrawManualLabelmeTargets(manual_result, &preview);
      cv::putText(preview,
                  "manual total=" + std::to_string(manual_result.total_targets) +
                      "/" + std::to_string(expected_total),
                  cv::Point(20, 30), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                  cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
      cv::imwrite(debug_path.string(), preview);
      std::lock_guard<std::mutex> lock(mutex_);
      latest_debug_ = preview.clone();
    }

    AddLog("manual", "info",
           "loaded LabelMe result " + json_path.string() +
               " targets=" + std::to_string(manual_result.total_targets) +
               "/" + std::to_string(expected_total) +
               " counts=" + ManualLabelmeCountsSummary(manual_result));
    std::ostringstream data;
    data << "{\"json_path\":" << Q(json_path.string())
         << ",\"debug_path\":" << Q(debug_path.string())
         << ",\"target_count\":" << manual_result.total_targets
         << ",\"expected_count\":" << expected_total
         << ",\"counts\":{";
    bool first = true;
    for (PieceColor color : ManagedPieceColors()) {
      if (!first) {
        data << ",";
      }
      first = false;
      const auto it = manual_result.targets_by_color.find(color);
      const int count = it == manual_result.targets_by_color.end()
                            ? 0
                            : static_cast<int>(it->second.size());
      data << Q(PieceColorToString(color)) << ":" << count;
    }
    data << "},\"warnings\":" << WarningsJson(manual_result.warnings)
         << "}";
    return JsonResponse(data.str(), "LabelMe result loaded");
  }

  // Re-run the pick-square extractor against the latest frame and show the
  // simplified recognition image (frame + center dot) without writing CSV.
  // Backs the "看识别图" button in the calibration pick tab.
  http::HttpResponse HandlePickSquarePreview(const http::HttpRequest& request) {
    cv::Mat frame;
    AppConfig draft_config;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!latest_frame_.empty()) {
        frame = latest_frame_.clone();
      }
      draft_config = config_;
    }
    if (frame.empty()) {
      return JsonError(409, "当前没有可识别的取料帧", "no_image");
    }
    draft_config.vision.mirror_image = false;

    calibration::PickExtractionResult extraction;
    std::string error;
    const calibration::PickExtractorOptions options =
        PickOptionsFromRequest(request);
    if (!calibration::ExtractPickSquares(frame, options, &extraction, &error)) {
      return JsonError(500, error, "extract_failed");
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_debug_ = extraction.debug_image.clone();
      latest_pick_preview_ = extraction.debug_image.clone();
    }
    std::ostringstream data;
    data << "{\"count\":" << extraction.detections.size()
         << ",\"warning\":" << Q(extraction.warning) << "}";
    return JsonResponse(data.str(), "pick square preview rendered");
  }

  // Export a LabelMe draft for the detected pick squares so the operator can
  // correct the frames by hand and write the corrected centers back to CSV.
  http::HttpResponse HandleExportPickSquareDraft(const http::HttpRequest& request) {
    cv::Mat frame;
    AppConfig draft_config;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!latest_frame_.empty()) {
        frame = latest_frame_.clone();
      }
      draft_config = config_;
    }
    if (frame.empty()) {
      return JsonError(409, "当前没有可导出的取料帧", "no_image");
    }
    draft_config.vision.mirror_image = false;

    calibration::PickExtractionResult extraction;
    std::string error;
    const calibration::PickExtractorOptions options =
        PickOptionsFromRequest(request);
    if (!calibration::ExtractPickSquares(frame, options, &extraction, &error)) {
      return JsonError(500, error, "extract_failed");
    }

    const fs::path root = ManualDraftRoot();
    std::error_code ec;
    fs::create_directories(root, ec);
    if (ec) {
      return JsonError(500, "创建 LabelMe 草稿目录失败: " + ec.message(),
                       "mkdir_failed");
    }
    const std::string basename = "pick_square_draft_" + NowStamp();
    const std::string image_name = basename + ".png";
    const fs::path image_path = root / image_name;
    const fs::path debug_path = root / (basename + "_debug.png");
    const fs::path json_path = root / (basename + ".json");
    if (!cv::imwrite(image_path.string(), frame)) {
      return JsonError(500, "保存 LabelMe clean 图片失败", "image_save_failed");
    }
    if (!extraction.debug_image.empty()) {
      cv::imwrite(debug_path.string(), extraction.debug_image);
      std::lock_guard<std::mutex> lock(mutex_);
      latest_debug_ = extraction.debug_image.clone();
    }
    std::ofstream json_output(json_path);
    if (!json_output.is_open()) {
      return JsonError(500, "保存 LabelMe JSON 失败", "json_save_failed");
    }
    json_output << PickSquareLabelmeDraftJson(
        extraction, image_name,
        static_cast<int>(extraction.detections.size()));
    json_output.close();

    std::ostringstream data;
    data << "{\"json_path\":" << Q(json_path.string())
         << ",\"debug_path\":" << Q(debug_path.string())
         << ",\"target_count\":" << extraction.detections.size()
         << ",\"expected_count\":" << extraction.detections.size() << "}";
    return JsonResponse(data.str(), "pick square LabelMe draft exported");
  }

  // Parse a corrected pick-square LabelMe JSON into per-label frame centers.
  // On failure writes an error message into `*error` and returns false.
  bool ParsePickSquareCorrections(const fs::path& json_path,
                                  std::map<std::string, cv::Point2d>* centers,
                                  std::vector<std::string>* warnings,
                                  std::string* error) {
    if (centers == nullptr || warnings == nullptr) {
      if (error != nullptr) {
        *error = "parse output pointer is null";
      }
      return false;
    }
    centers->clear();
    nlohmann::json root;
    try {
      std::ifstream input(json_path);
      input >> root;
    } catch (const std::exception& e) {
      if (error != nullptr) {
        *error = std::string("invalid LabelMe JSON: ") + e.what();
      }
      return false;
    }
    if (!root.is_object() || !root.contains("shapes") ||
        !root["shapes"].is_array()) {
      if (error != nullptr) {
        *error = "LabelMe JSON missing shapes array";
      }
      return false;
    }

    int shape_index = 0;
    for (const nlohmann::json& shape : root["shapes"]) {
      ++shape_index;
      const std::string label = shape.value("label", std::string());
      if (label.empty()) {
        warnings->push_back("shape " + std::to_string(shape_index) +
                            ": empty label");
        continue;
      }
      std::vector<cv::Point2f> points;
      if (!shape.contains("points") || !shape["points"].is_array() ||
          shape["points"].size() < 3) {
        warnings->push_back("shape " + std::to_string(shape_index) +
                            ": polygon needs at least 3 points");
        continue;
      }
      bool points_ok = true;
      for (const nlohmann::json& item : shape["points"]) {
        if (!item.is_array() || item.size() < 2 || !item[0].is_number() ||
            !item[1].is_number()) {
          points_ok = false;
          break;
        }
        points.emplace_back(static_cast<float>(item[0].get<double>()),
                            static_cast<float>(item[1].get<double>()));
      }
      if (!points_ok) {
        warnings->push_back("shape " + std::to_string(shape_index) +
                            ": invalid polygon point");
        continue;
      }
      const cv::RotatedRect frame_rect = cv::minAreaRect(points);
      (*centers)[label] =
          cv::Point2d(frame_rect.center.x, frame_rect.center.y);
    }
    return true;
  }

  // Draw the corrected square frames + center dots over the current frame so
  // the operator can review before writing anything back to CSV.
  void DrawPickSquareCorrections(const std::map<std::string, cv::Point2d>& centers,
                                 cv::Mat* image) {
    if (image == nullptr || image->empty()) {
      return;
    }
    // The frames themselves are stored only in the JSON; here we draw the
    // center dots which are what the pick calibration actually consumes.
    for (const auto& entry : centers) {
      const cv::Point center(cvRound(entry.second.x), cvRound(entry.second.y));
      cv::circle(*image, center, 3, cv::Scalar(0, 0, 255), -1, cv::LINE_AA);
    }
  }

  // Read a corrected pick-square LabelMe JSON and show the corrected centers on
  // the recognition preview WITHOUT touching the CSV, so the operator can review
  // before deciding whether to write back.
  http::HttpResponse HandleReviewPickSquareResult(
      const http::HttpRequest& request) {
    fs::path json_path;
    std::string error;
    if (!ResolveManualDraftJson(Param(request, "json_path", ""), &json_path,
                                &error)) {
      return JsonError(400, error, "bad_labelme_path");
    }

    std::map<std::string, cv::Point2d> centers;
    std::vector<std::string> warnings;
    if (!ParsePickSquareCorrections(json_path, &centers, &warnings, &error)) {
      return JsonError(400, error, "labelme_parse_failed");
    }

    cv::Mat preview;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!latest_frame_.empty()) {
        preview = latest_frame_.clone();
      }
    }
    if (!preview.empty()) {
      DrawPickSquareCorrections(centers, &preview);
      std::lock_guard<std::mutex> lock(mutex_);
      latest_debug_ = preview.clone();
      latest_pick_preview_ = preview.clone();
    }

    const int expected_total =
        ManualLabelmeExpectedTotal(json_path.string(),
                                   static_cast<int>(centers.size()));
    AddLog("manual", "info",
           "reviewed pick-square LabelMe result " + json_path.string() +
               " shapes=" + std::to_string(centers.size()) + "/" +
               std::to_string(expected_total) + " (no CSV write)");
    std::ostringstream data;
    data << "{\"target_count\":" << centers.size()
         << ",\"expected_count\":" << expected_total
         << ",\"warnings\":" << WarningsJson(warnings) << "}";
    return JsonResponse(data.str(), "pick square LabelMe result reviewed");
  }

  // Load a corrected pick-square LabelMe JSON and write each shape's frame
  // center back into the active pick session CSV by label.
  http::HttpResponse HandleLoadPickSquareResult(
      const http::HttpRequest& request) {
    SessionPaths paths;
    std::string error;
    if (!CheckSession(CalibrationArea::kPick, Param(request, "session_id"),
                      &paths, &error)) {
      return JsonError(400, error, "bad_session");
    }
    fs::path json_path;
    if (!ResolveManualDraftJson(Param(request, "json_path", ""), &json_path,
                                &error)) {
      return JsonError(400, error, "bad_labelme_path");
    }

    std::map<std::string, cv::Point2d> centers;
    std::vector<std::string> warnings;
    if (!ParsePickSquareCorrections(json_path, &centers, &warnings, &error)) {
      return JsonError(400, error, "labelme_parse_failed");
    }

    int written = 0;
    for (const auto& entry : centers) {
      bool review = false;
      if (!calibration::UpsertSourcePoint(
              paths, entry.first, entry.second.x, entry.second.y, &review,
              &error)) {
        return JsonError(500, error, "upsert_failed");
      }
      ++written;
    }

    // Show the corrected centers on the recognition preview.
    cv::Mat preview;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!latest_frame_.empty()) {
        preview = latest_frame_.clone();
      }
    }
    if (!preview.empty()) {
      DrawPickSquareCorrections(centers, &preview);
      std::lock_guard<std::mutex> lock(mutex_);
      latest_debug_ = preview.clone();
      latest_pick_preview_ = preview.clone();
    }

    const int expected_total =
        ManualLabelmeExpectedTotal(json_path.string(),
                                   static_cast<int>(centers.size()));
    AddLog("manual", "info",
           "wrote pick-square LabelMe result " + json_path.string() +
               " written=" + std::to_string(written) +
               "/" + std::to_string(expected_total));
    std::ostringstream data;
    data << "{\"target_count\":" << written
         << ",\"expected_count\":" << expected_total
         << ",\"warnings\":" << WarningsJson(warnings) << "}";
    return JsonResponse(data.str(), "pick square LabelMe result written back");
  }

  // Export an empty LabelMe JSON bound to the current frame so the operator can
  // annotate the four tray corner holes as point shapes (TL/TR/BL/BR).
  http::HttpResponse HandleExportTrayCorners(
      const http::HttpRequest&) {
    cv::Mat frame;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!latest_frame_.empty()) {
        frame = latest_frame_.clone();
      }
    }
    if (frame.empty()) {
      return JsonError(409, "当前没有可标注的取料帧", "no_image");
    }
    const fs::path root = ManualDraftRoot();
    std::error_code ec;
    fs::create_directories(root, ec);
    if (ec) {
      return JsonError(500, "创建 LabelMe 草稿目录失败: " + ec.message(),
                       "mkdir_failed");
    }
    const std::string basename = "tray_corners_draft_" + NowStamp();
    const std::string image_name = basename + ".png";
    const fs::path image_path = root / image_name;
    const fs::path json_path = root / (basename + ".json");
    if (!cv::imwrite(image_path.string(), frame)) {
      return JsonError(500, "保存 LabelMe 图片失败", "image_save_failed");
    }
    std::ostringstream out;
    out << "{\n"
        << "  \"version\": \"5.5.0\",\n"
        << "  \"flags\": {},\n"
        << "  \"shapes\": [],\n"
        << "  \"imagePath\": " << Q(image_name) << ",\n"
        << "  \"imageData\": null,\n"
        << "  \"imageHeight\": " << frame.rows << ",\n"
        << "  \"imageWidth\": " << frame.cols << ",\n"
        << "  \"letbe_expected_total\": 4\n"
        << "}\n";
    std::ofstream json_output(json_path);
    if (!json_output.is_open()) {
      return JsonError(500, "保存 LabelMe JSON 失败", "json_save_failed");
    }
    json_output << out.str();
    json_output.close();

    AddLog("manual", "info",
           "exported tray-corners draft " + json_path.string());
    std::ostringstream data;
    data << "{\"json_path\":" << Q(json_path.string()) << "}";
    return JsonResponse(data.str(), "tray corners LabelMe draft exported");
  }

  // Parse the four TL/TR/BL/BR point shapes from a LabelMe JSON and persist
  // them as the manual tray calibration in app.yaml (via runtime_config_writer).
  http::HttpResponse HandleLoadTrayCorners(
      const http::HttpRequest& request) {
    fs::path json_path;
    std::string error;
    if (!ResolveManualDraftJson(Param(request, "json_path", ""), &json_path,
                                &error)) {
      return JsonError(400, error, "bad_labelme_path");
    }

    nlohmann::json root;
    try {
      std::ifstream input(json_path);
      input >> root;
    } catch (const std::exception& e) {
      return JsonError(400, std::string("invalid LabelMe JSON: ") + e.what(),
                       "labelme_parse_failed");
    }
    if (!root.is_object() || !root.contains("shapes") ||
        !root["shapes"].is_array()) {
      return JsonError(400, "LabelMe JSON missing shapes array",
                       "labelme_parse_failed");
    }

    std::map<std::string, cv::Point2d> corners;
    for (const nlohmann::json& shape : root["shapes"]) {
      const std::string label = shape.value("label", std::string());
      if (label != "TL" && label != "TR" && label != "BL" && label != "BR") {
        continue;
      }
      if (!shape.contains("points") || !shape["points"].is_array() ||
          shape["points"].empty()) {
        continue;
      }
      const nlohmann::json& first = shape["points"][0];
      if (!first.is_array() || first.size() < 2 || !first[0].is_number() ||
          !first[1].is_number()) {
        continue;
      }
      corners[label] =
          cv::Point2d(first[0].get<double>(), first[1].get<double>());
    }
    if (corners.size() != 4) {
      return JsonError(400, "需要 TL/TR/BL/BR 四个角点标注，当前 " +
                                std::to_string(corners.size()),
                       "incomplete_corners");
    }

    // Persist to app.yaml via the runtime config writer (adds the manual tray
    // fields so planner_node picks them up on the next launch).
    std::vector<runtime_config_writer::ConfigPatch> patches;
    const auto add_bool = [&](const std::string& path, bool value) {
      runtime_config_writer::ConfigPatch patch;
      patch.path = path;
      patch.value.type = runtime_config_writer::ValueType::kBool;
      patch.value.bool_value = value;
      patches.push_back(patch);
    };
    const auto add_point = [&](const std::string& path, const cv::Point2d& p) {
      runtime_config_writer::ConfigPatch patch;
      patch.path = path;
      patch.value.type = runtime_config_writer::ValueType::kDoubleArray;
      patch.value.double_array = {p.x, p.y};
      patches.push_back(patch);
    };
    add_bool("execution/use_manual_tray_corners", true);
    add_bool("execution/use_visual_tray", true);
    add_point("execution/manual_tray_tl", corners["TL"]);
    add_point("execution/manual_tray_tr", corners["TR"]);
    add_point("execution/manual_tray_bl", corners["BL"]);
    add_point("execution/manual_tray_br", corners["BR"]);

    runtime_config_writer::ConfigWriteResult write_result;
    if (!runtime_config_writer::WriteRuntimeConfig(app_config_path_, patches,
                                                   "manual_tray", &write_result,
                                                   &error)) {
      return JsonError(500, error, "config_write_failed");
    }

    // Reflect the change in the in-memory config for this process too.
    {
      std::lock_guard<std::mutex> lock(mutex_);
      config_.execution.use_manual_tray_corners = true;
      config_.execution.use_visual_tray = true;
      config_.execution.manual_tray_tl = {corners["TL"].x, corners["TL"].y};
      config_.execution.manual_tray_tr = {corners["TR"].x, corners["TR"].y};
      config_.execution.manual_tray_bl = {corners["BL"].x, corners["BL"].y};
      config_.execution.manual_tray_br = {corners["BR"].x, corners["BR"].y};
    }

    AddLog("manual", "info",
           "loaded tray corners TL=" + std::to_string(corners["TL"].x) + "," +
               std::to_string(corners["TL"].y) + " TR=" +
               std::to_string(corners["TR"].x) + "," +
               std::to_string(corners["TR"].y) + " BL=" +
               std::to_string(corners["BL"].x) + "," +
               std::to_string(corners["BL"].y) + " BR=" +
               std::to_string(corners["BR"].x) + "," +
               std::to_string(corners["BR"].y));
    std::ostringstream data;
    data << "{\"tl\":[" << corners["TL"].x << "," << corners["TL"].y << "]"
         << ",\"tr\":[" << corners["TR"].x << "," << corners["TR"].y << "]"
         << ",\"bl\":[" << corners["BL"].x << "," << corners["BL"].y << "]"
         << ",\"br\":[" << corners["BR"].x << "," << corners["BR"].y << "]"
         << ",\"backup_path\":" << Q(write_result.backup_path.string()) << "}";
    return JsonResponse(data.str(), "manual tray corners saved");
  }

  bool StartProcess(ProcessInfo* process,
                    const std::string& command,
                    std::string* error) {
    if (process == nullptr) {
      return false;
    }
    if (IsRunningPid(process->pid)) {
      if (error != nullptr) {
        *error = process->name + " already running from UI";
      }
      return false;
    }
    const pid_t pid = ::fork();
    if (pid < 0) {
      if (error != nullptr) {
        *error = "fork failed";
      }
      return false;
    }
    if (pid == 0) {
      ::setpgid(0, 0);
      ::execl("/bin/bash", "bash", "-c", command.c_str(), static_cast<char*>(nullptr));
      _exit(127);
    }
    process->pid = pid;
    process->command = command;
    process->exit_code = 0;
    AddLog("process", "info", "started " + process->name + " pid=" +
                                 std::to_string(pid));
    return true;
  }

  bool StopProcess(ProcessInfo* process) {
    if (process == nullptr || process->pid <= 0) {
      return true;
    }
    if (IsRunningPid(process->pid)) {
      ::kill(-process->pid, SIGTERM);
      for (int i = 0; i < 20; ++i) {
        int status = 0;
        const pid_t waited = ::waitpid(process->pid, &status, WNOHANG);
        if (waited == process->pid) {
          break;
        }
        ros::Duration(0.05).sleep();
      }
      if (IsRunningPid(process->pid)) {
        ::kill(-process->pid, SIGKILL);
      }
    }
    AddLog("process", "info", "stopped " + process->name);
    process->pid = -1;
    return true;
  }

  http::HttpResponse HandleStopProcess(ProcessInfo* process) {
    StopProcess(process);
    return JsonResponse("{}", "stopped");
  }

  http::HttpResponse HandleStopCamera() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++tray_verification_.generation;
      tray_verification_.valid = false;
      tray_verification_.safe_move_completed = false;
      tray_verification_.grid = calibration::TrayGridResult();
      tray_verification_.captured_frame.release();
    }
    return HandleStopProcess(&camera_);
  }

  http::HttpResponse HandleStartCamera(const http::HttpRequest& request) {
    double configured_exposure = 15.0;
    double configured_gain = 15.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      configured_exposure = config_.camera.color_exposure;
      configured_gain = config_.camera.color_gain;
    }
    const auto exposure = ParseDouble(
        Param(request, "color_exposure", NumJson(configured_exposure)));
    const auto gain =
        ParseDouble(Param(request, "color_gain", NumJson(configured_gain)));
    if (!exposure.has_value() || !gain.has_value() ||
        !std::isfinite(*exposure) || !std::isfinite(*gain) ||
        *exposure < 0.0 || *gain < 0.0) {
      return JsonError(
          400, "camera exposure and gain must be finite non-negative numbers",
          "bad_camera_settings");
    }
    std::ostringstream command;
    command << "roslaunch orbbec_camera gemini_330_series.launch "
            << "color_width:=1280 color_height:=720 color_fps:=30 "
            << "color_mirror:=false color_flip:=false color_powerline_freq:=50hz "
            << "enable_color_auto_exposure:=false "
            << "color_exposure:=" << *exposure << " color_gain:=" << *gain << " "
            << "enable_color_auto_white_balance:=true";
    std::string error;
    if (!StartProcess(&camera_, command.str(), &error)) {
      return JsonError(400, error, "process_start_failed");
    }
    AddLog("process", "info",
           "camera requested exposure=" + NumJson(*exposure) +
               " gain=" + NumJson(*gain));
    return JsonResponse("{\"color_exposure\":" + NumJson(*exposure) +
                            ",\"color_gain\":" + NumJson(*gain) + "}",
                        "camera started");
  }

  http::HttpResponse HandleStartRectified() {
    const std::string command =
        "ROS_NAMESPACE=/camera/color rosrun image_proc image_proc";
    std::string error;
    if (!StartProcess(&rectified_, command, &error)) {
      return JsonError(400, error, "process_start_failed");
    }
    return JsonResponse("{}", "rectified started");
  }

  http::HttpResponse HandleStartXarm(const http::HttpRequest& request) {
    std::lock_guard<std::mutex> lifecycle_lock(xarm_lifecycle_mutex_);
    const std::string supplied_ip =
        Param(request, "ip", config_.robot.ip_address);
    std::string ip;
    std::string error;
    if (!ValidateIpv4Literal(supplied_ip, &ip, &error)) {
      return JsonError(400, error, "invalid_robot_ip");
    }

    const bool already_running = IsRunningPid(xarm_.pid);
    if (already_running) {
      RobotConnectionSnapshot current;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        current = xarm_connection_.Snapshot(
            ros::WallTime::now().toSec(), true,
            config_.robot.connect_timeout_sec,
            config_.robot.state_freshness_sec);
      }
      if (current.requested_ip != ip) {
        return JsonError(409,
                         "xArm driver is already running for another IP",
                         "robot_ip_conflict");
      }
      if (current.phase == RobotConnectionPhase::kReady) {
        return JsonResponse("{\"ip\":" + Q(ip) +
                                ",\"connection_state\":\"ready\"}",
                            "xArm already connected");
      }
      return JsonError(409,
                       "xArm driver is running but live feedback is not ready",
                       "robot_not_ready");
    }

    if (xarm_.pid > 0) {
      std::lock_guard<std::mutex> lock(mutex_);
      xarm_connection_.Stop();
    }

    std::uint64_t feedback_before_start = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      feedback_before_start = xarm_feedback_generation_;
      xarm_connection_.Start(ip, ros::WallTime::now().toSec(),
                             feedback_before_start);
    }
    const std::string command =
        "roslaunch xarm_bringup xarm6_server.launch robot_ip:=" + ip +
        " report_type:=normal";
    if (!StartProcess(&xarm_, command, &error)) {
      std::lock_guard<std::mutex> lock(mutex_);
      xarm_connection_.Stop();
      return JsonError(400, error, "process_start_failed");
    }
    AddLog("process", "info", "xArm requested ip=" + ip);

    const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(config_.robot.connect_timeout_sec));
    RobotConnectionSnapshot connection;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      while (true) {
        connection = xarm_connection_.Snapshot(
            ros::WallTime::now().toSec(), IsRunningPid(xarm_.pid),
            config_.robot.connect_timeout_sec,
            config_.robot.state_freshness_sec);
        if (connection.phase != RobotConnectionPhase::kStarting) {
          break;
        }
        const auto poll_deadline = std::min(
            deadline,
            std::chrono::steady_clock::now() + std::chrono::milliseconds(100));
        xarm_feedback_ready_.wait_until(lock, poll_deadline);
        if (std::chrono::steady_clock::now() >= deadline) {
          connection = xarm_connection_.Snapshot(
              ros::WallTime::now().toSec(), IsRunningPid(xarm_.pid),
              config_.robot.connect_timeout_sec,
              config_.robot.state_freshness_sec);
          break;
        }
      }
    }
    if (connection.phase != RobotConnectionPhase::kReady) {
      const int status = connection.reason.find("timed out") != std::string::npos
                             ? 504
                             : 503;
      return JsonError(status, connection.reason, "robot_connect_failed");
    }
    return JsonResponse("{\"ip\":" + Q(ip) +
                            ",\"connection_state\":\"ready\"}",
                        "xArm connected");
  }

  http::HttpResponse HandleStopXarm() {
    std::lock_guard<std::mutex> lifecycle_lock(xarm_lifecycle_mutex_);
    if (IsRunningPid(runtime_.pid)) {
      return JsonError(409,
                       "cannot stop xArm while the runtime process is active",
                       "runtime_active");
    }
    StopProcess(&xarm_);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      xarm_connection_.Stop();
      xarm_feedback_ready_.notify_all();
    }
    return JsonResponse("{}", "xArm stopped");
  }

  http::HttpResponse HandleConfirmRobotCalibration() {
    std::lock_guard<std::mutex> lifecycle_lock(xarm_lifecycle_mutex_);
    std::lock_guard<std::mutex> lock(mutex_);
    const RobotConnectionSnapshot current = xarm_connection_.Snapshot(
        ros::WallTime::now().toSec(), IsRunningPid(xarm_.pid),
        config_.robot.connect_timeout_sec, config_.robot.state_freshness_sec);
    std::string error;
    if (!xarm_connection_.ConfirmCalibration(current, &error)) {
      return JsonError(409, error, "robot_not_ready");
    }
    return JsonResponse("{\"ip\":" + Q(current.requested_ip) + "}",
                        "calibration confirmed for connected robot");
  }

  std::optional<SessionPaths>* SessionSlot(CalibrationArea area) {
    return area == CalibrationArea::kPick ? &pick_session_ : &place_session_;
  }

  http::HttpResponse HandleCreateSession(CalibrationArea area) {
    std::string error;
    std::optional<SessionPaths> session =
        calibration::CreateSession(bd_rect_root_, area, NowStamp(), &error);
    if (!session.has_value()) {
      return JsonError(500, error, "session_create_failed");
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      *SessionSlot(area) = *session;
      if (area == CalibrationArea::kPick) {
        pick_fit_.reset();
      } else {
        place_fit_.reset();
      }
    }
    AddLog("session", "info", "created " + session->session_id);
    return JsonResponse("{\"session\":" + SessionJson(session) + "}",
                        "session created");
  }

  bool CheckSession(CalibrationArea area,
                    const std::string& session_id,
                    SessionPaths* paths,
                    std::string* error) {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::optional<SessionPaths>& session =
        area == CalibrationArea::kPick ? pick_session_ : place_session_;
    if (!session.has_value()) {
      if (error != nullptr) {
        *error = "no active " + AreaText(area) + " session";
      }
      return false;
    }
    if (!session_id.empty() && session->session_id != session_id) {
      if (error != nullptr) {
        *error = "stale session id";
      }
      return false;
    }
    if (paths != nullptr) {
      *paths = *session;
    }
    return true;
  }

  http::HttpResponse HandleInitPlaceTemplate(const http::HttpRequest& request) {
    SessionPaths paths;
    std::string error;
    if (!CheckSession(CalibrationArea::kPlace, Param(request, "session_id"),
                      &paths, &error)) {
      return JsonError(400, error, "bad_session");
    }
    if (!calibration::InitPlaceTemplate(paths, &error)) {
      return JsonError(500, error, "template_failed");
    }
    MarkFitStale(CalibrationArea::kPlace);
    AddLog("session", "info", "place default 9 points initialized in " +
                                  paths.session_id);
    return JsonResponse("{\"count\":9,\"pairs_csv\":" + Q(paths.pairs_csv.string()) +
                            "}",
                        "place template initialized");
  }

  http::HttpResponse HandlePairs(CalibrationArea area) {
    SessionPaths paths;
    std::string error;
    if (!CheckSession(area, "", &paths, &error)) {
      return JsonError(400, error, "bad_session");
    }
    std::vector<SessionRow> rows;
    if (!calibration::LoadSessionRows(paths, &rows, &error)) {
      return JsonError(500, error, "load_pairs_failed");
    }
    return JsonResponse("{\"rows\":" + RowsJson(rows) + "}");
  }

  http::HttpResponse HandleUpsertPlaceSource(const http::HttpRequest& request) {
    SessionPaths paths;
    std::string error;
    if (!CheckSession(CalibrationArea::kPlace, Param(request, "session_id"),
                      &paths, &error)) {
      return JsonError(400, error, "bad_session");
    }
    const std::string label = Param(request, "label");
    const auto x = ParseDouble(Param(request, "source_x"));
    const auto y = ParseDouble(Param(request, "source_y"));
    if (label.empty() || !x.has_value() || !y.has_value()) {
      return JsonError(400, "label/source_x/source_y required", "bad_request");
    }
    bool review = false;
    if (!calibration::UpsertSourcePoint(paths, label, *x, *y, &review, &error)) {
      return JsonError(500, error, "upsert_failed");
    }
    MarkFitStale(CalibrationArea::kPlace);
    return JsonResponse("{\"pose_needs_review\":" + BoolJson(review) + "}",
                        "place coordinate saved");
  }

  http::HttpResponse HandleSetSelection(const http::HttpRequest& request) {
    const auto area = ParseArea(Param(request, "area"));
    const std::string session_id = Param(request, "session_id");
    const std::string label = Param(request, "label");
    if (!area.has_value() || session_id.empty() || label.empty()) {
      return JsonError(400, "area/session_id/label required", "bad_request");
    }
    SessionPaths paths;
    std::string error;
    if (!CheckSession(*area, session_id, &paths, &error)) {
      return JsonError(400, error, "bad_session");
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      selection_ = Selection{*area, session_id, label};
    }
    return JsonResponse("{}", "selection updated");
  }

  calibration::PickExtractorOptions PickOptionsFromRequest(
      const http::HttpRequest& request) {
    calibration::PickExtractorOptions options;
    std::string prefix = "p";
    int start_index = 1;
    const std::string start_label = Param(request, "start_label", "p01");
    ParseStartLabel(start_label, &prefix, &start_index);
    options.label_prefix = prefix;
    options.start_index = start_index;
    options.expected_count = ParseInt(Param(request, "point_count", "0")).value_or(0);
    options.max_count = options.expected_count;
    options.top_face_refine_enabled =
        ParseBoolParam(Param(request, "top_face_refine_enabled", "1"), true);
    const std::string backend = Param(request, "top_face_backend", "hsv");
    if (backend == "yolo") {
      options.top_face_backend = calibration::PickTopFaceBackend::kYolo;
    } else {
      options.top_face_backend = calibration::PickTopFaceBackend::kHsv;
    }
    options.fallback_to_rect =
        ParseBoolParam(Param(request, "fallback_to_rect", "0"), false);
    options.yolo_model_path = Param(request, "yolo_model_path", "");
    options.yolo_service_name =
        Param(request, "yolo_service_name", "/letbe/yolo_top_face_refine");
    options.yolo_imgsz = ParseInt(Param(request, "yolo_imgsz", "320")).value_or(320);
    options.yolo_conf = ParseDouble(Param(request, "yolo_conf", "0.25")).value_or(0.25);
    options.yolo_roi_expand_px =
        ParseInt(Param(request, "yolo_roi_expand_px", "18")).value_or(18);
    options.yolo_fallback_to_hsv =
        ParseBoolParam(Param(request, "yolo_fallback_to_hsv", "1"), true);
    options.roi_expand = ParseInt(Param(request, "roi_expand", "10")).value_or(10);
    options.top_v_percentile =
        ParseDouble(Param(request, "top_v_percentile", "65")).value_or(65.0);
    options.top_v_offset =
        ParseDouble(Param(request, "top_v_offset", "5")).value_or(5.0);
    options.top_s_min = ParseDouble(Param(request, "top_s_min", "20")).value_or(20.0);
    options.top_s_max =
        ParseDouble(Param(request, "top_s_max", "255")).value_or(255.0);
    options.top_h_min =
        ParseDouble(Param(request, "top_h_min", "-1")).value_or(-1.0);
    options.top_h_max =
        ParseDouble(Param(request, "top_h_max", "-1")).value_or(-1.0);
    options.top_open_size =
        ParseInt(Param(request, "top_open_size", "3")).value_or(3);
    options.top_close_size =
        ParseInt(Param(request, "top_close_size", "7")).value_or(7);
    options.top_area_ratio_min =
        ParseDouble(Param(request, "top_area_ratio_min", "0.35")).value_or(0.35);
    options.top_area_ratio_max =
        ParseDouble(Param(request, "top_area_ratio_max", "1.05")).value_or(1.05);
    options.top_ratio_min =
        ParseDouble(Param(request, "top_ratio_min", "0.60")).value_or(0.60);
    options.top_ratio_max =
        ParseDouble(Param(request, "top_ratio_max", "1.60")).value_or(1.60);
    return options;
  }

  bool CaptureFreshCircleFrames(std::vector<cv::Mat>* frames,
                                std::string* status) {
    if (frames == nullptr) {
      if (status != nullptr) {
        *status = "INVALID_OUTPUT";
      }
      return false;
    }

    std::unique_lock<std::mutex> lock(mutex_);
    if (circle_capture_active_) {
      if (status != nullptr) {
        *status = "CAPTURE_BUSY";
      }
      return false;
    }
    circle_capture_frames_.clear();
    circle_capture_active_ = true;
    const bool ready = circle_frames_ready_.wait_for(
        lock, std::chrono::seconds(5),
        [this]() { return circle_capture_frames_.size() == kCircleFrameCount; });
    circle_capture_active_ = false;
    if (!ready) {
      circle_capture_frames_.clear();
      if (status != nullptr) {
        *status = "CAMERA_TIMEOUT";
      }
      return false;
    }

    frames->swap(circle_capture_frames_);
    circle_capture_frames_.clear();
    if (status != nullptr) {
      *status = "OK";
    }
    return true;
  }

  http::HttpResponse HandleCirclePickCapture(
      const http::HttpRequest& request,
      const SessionPaths& paths,
      const std::string& round_name) {
    std::unique_lock<std::mutex> request_lock(circle_request_mutex_,
                                               std::try_to_lock);
    if (!request_lock.owns_lock()) {
      return JsonError(409, "circle capture already running", "CAPTURE_BUSY");
    }

    const std::string label = Param(request, "start_label", "p01");
    if (!calibration::NextCalibrationLabel(label).has_value()) {
      return JsonError(400, "invalid start_label", "INVALID_LABEL");
    }

    std::vector<cv::Mat> frames;
    std::string status;
    if (!CaptureFreshCircleFrames(&frames, &status)) {
      const int http_status = status == "CAPTURE_BUSY" ? 409 : 422;
      return JsonError(http_status, "circle capture failed: " + status, status);
    }

    for (const cv::Mat& frame : frames) {
      if (frame.type() != CV_8UC3 ||
          frame.cols != config_.camera.color_width ||
          frame.rows != config_.camera.color_height) {
        return JsonError(422, "circle frame size or type is invalid",
                         "INVALID_IMAGE_SIZE");
      }
    }

    const calibration::CirclePickExtractionResult extraction =
        calibration::ExtractCirclePickPoint(frames, label);
    if (!extraction.ok) {
      return JsonError(422, "circle extraction failed: " + extraction.status,
                       extraction.status);
    }

    const fs::path frame_path = paths.frames / (round_name + ".png");
    const fs::path debug_path = paths.frames / (round_name + "_debug.png");
    const fs::path mask_path = paths.frames / (round_name + "_mask.png");
    try {
      if (!cv::imwrite(frame_path.string(), extraction.representative_frame) ||
          !cv::imwrite(debug_path.string(), extraction.debug_image) ||
          !cv::imwrite(mask_path.string(), extraction.mask)) {
        return JsonError(500, "failed to write circle capture images",
                         "image_write_failed");
      }
    } catch (const std::exception& error) {
      return JsonError(500,
                       std::string("failed to write circle capture images: ") +
                           error.what(),
                       "image_write_failed");
    }

    bool review = false;
    std::string error;
    if (!calibration::UpsertSourcePoint(
            paths, extraction.label, extraction.center.x, extraction.center.y,
            &review, &error)) {
      return JsonError(500, error, "upsert_failed");
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_debug_ = extraction.debug_image.clone();
    }
    MarkFitStale(CalibrationArea::kPick);
    AddLog("capture", "info",
           "circle middle saved label=" + extraction.label +
               " valid_frames=" + std::to_string(extraction.valid_frames));

    std::ostringstream data;
    data << "{\"pixel_method\":\"circle_middle\""
         << ",\"count\":1"
         << ",\"review_count\":" << (review ? 1 : 0)
         << ",\"label\":" << Q(extraction.label)
         << ",\"next_label\":" << Q(extraction.next_label)
         << ",\"center\":[" << NumJson(extraction.center.x) << ","
         << NumJson(extraction.center.y) << "]"
         << ",\"valid_frames\":" << extraction.valid_frames
         << ",\"center_mad_px\":" << NumJson(extraction.center_mad_px)
         << ",\"center_max_error_px\":"
         << NumJson(extraction.center_max_error_px)
         << ",\"midpoint_error_px\":"
         << NumJson(extraction.midpoint_error_px)
         << ",\"frame\":" << Q(frame_path.string())
         << ",\"debug\":" << Q(debug_path.string())
         << ",\"mask\":" << Q(mask_path.string()) << "}";
    return JsonResponse(data.str(), "circle middle captured");
  }

  http::HttpResponse HandlePickCapture(const http::HttpRequest& request) {
    SessionPaths paths;
    std::string error;
    if (!CheckSession(CalibrationArea::kPick, Param(request, "session_id"),
                      &paths, &error)) {
      return JsonError(400, error, "bad_session");
    }

    const std::string method = Param(request, "pixel_method", "square");
    if (method != "square" && method != "circle_middle") {
      return JsonError(400, "invalid pixel_method", "bad_request");
    }

    const int round = ParseInt(Param(request, "round", "1")).value_or(1);
    std::ostringstream round_name;
    round_name << "round_" << std::setw(2) << std::setfill('0') << round;
    if (method == "circle_middle") {
      return HandleCirclePickCapture(request, paths, round_name.str());
    }

    cv::Mat frame;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!latest_frame_.empty()) {
        frame = latest_frame_.clone();
      }
    }
    if (frame.empty()) {
      return JsonError(400, "no image frame", "no_image");
    }

    const fs::path frame_path = paths.frames / (round_name.str() + ".png");
    const fs::path debug_path = paths.frames / (round_name.str() + "_debug.png");
    const fs::path mask_path = paths.frames / (round_name.str() + "_mask.png");
    const fs::path top_path = paths.frames / (round_name.str() + "_topface.png");
    cv::imwrite(frame_path.string(), frame);

    calibration::PickExtractionResult extraction;
    const calibration::PickExtractorOptions options = PickOptionsFromRequest(request);
    if (!calibration::ExtractPickSquares(frame, options, &extraction, &error)) {
      return JsonError(500, error, "extract_failed");
    }
    cv::imwrite(debug_path.string(), extraction.debug_image);
    cv::imwrite(mask_path.string(), extraction.formal_mask);
    cv::imwrite(top_path.string(), extraction.top_mask);

    int review_count = 0;
    for (const calibration::PickDetection& detection : extraction.detections) {
      bool review = false;
      if (!calibration::UpsertSourcePoint(paths, detection.label, detection.center.x,
                                          detection.center.y, &review, &error)) {
        return JsonError(500, error, "upsert_failed");
      }
      if (review) {
        ++review_count;
      }
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_debug_ = extraction.debug_image.clone();
    }
    MarkFitStale(CalibrationArea::kPick);

    std::ostringstream data;
    data << "{\"count\":" << extraction.detections.size()
         << ",\"review_count\":" << review_count
         << ",\"warning\":" << Q(extraction.warning)
         << ",\"frame\":" << Q(frame_path.string())
         << ",\"debug\":" << Q(debug_path.string()) << "}";
    return JsonResponse(data.str(), "pick frame captured");
  }

  bool LatestPose(std::array<double, 6>* pose, std::string* error) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_pose_) {
      if (error != nullptr) {
        *error = "no xArm feedback";
      }
      return false;
    }
    const double age = (ros::Time::now() - latest_pose_time_).toSec();
    if (age > 1.5) {
      if (error != nullptr) {
        *error = "xArm feedback stale";
      }
      return false;
    }
    if (pose != nullptr) {
      *pose = latest_pose_;
    }
    return true;
  }

  bool ResolveRequestTarget(const http::HttpRequest& request,
                            CalibrationArea* area,
                            SessionPaths* paths,
                            std::string* label,
                            std::string* error) {
    const auto parsed_area = ParseArea(Param(request, "area"));
    const std::string request_label = Param(request, "label");
    const std::string request_session = Param(request, "session_id");
    if (parsed_area.has_value() && !request_label.empty()) {
      if (!CheckSession(*parsed_area, request_session, paths, error)) {
        return false;
      }
      if (area != nullptr) *area = *parsed_area;
      if (label != nullptr) *label = request_label;
      return true;
    }

    Selection selected;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      selected = selection_;
    }
    if (selected.session_id.empty() || selected.label.empty()) {
      if (error != nullptr) {
        *error = "no selected point";
      }
      return false;
    }
    if (!CheckSession(selected.area, selected.session_id, paths, error)) {
      return false;
    }
    if (area != nullptr) *area = selected.area;
    if (label != nullptr) *label = selected.label;
    return true;
  }

  bool FindSessionRow(const SessionPaths& paths,
                      const std::string& label,
                      SessionRow* row,
                      std::string* error) {
    std::vector<SessionRow> rows;
    if (!calibration::LoadSessionRows(paths, &rows, error)) {
      return false;
    }
    for (const SessionRow& candidate : rows) {
      if (candidate.label == label) {
        if (row != nullptr) {
          *row = candidate;
        }
        return true;
      }
    }
    if (error != nullptr) {
      *error = "label not found: " + label;
    }
    return false;
  }

  bool PredictTarget(CalibrationArea area,
                     const SessionRow& row,
                     double safe_z,
                     std::array<double, 6>* pose,
                     std::string* error) {
    if (!row.source_x.has_value() || !row.source_y.has_value()) {
      if (error != nullptr) {
        *error = "selected point has no source coordinates";
      }
      return false;
    }
    const PlanarTransform2D& transform =
        area == CalibrationArea::kPick ? config_.calibration.pick_transform
                                       : config_.calibration.place_transform;
    const cv::Point2d xy = ApplyPlanarTransform(transform, *row.source_x, *row.source_y);
    if (!IsFinitePoint(xy) || !std::isfinite(safe_z)) {
      if (error != nullptr) {
        *error = "predicted target is invalid";
      }
      return false;
    }
    const double roll = area == CalibrationArea::kPick
                            ? config_.move_service.pick_roll_rad
                            : config_.move_service.place_roll_rad;
    const double pitch = area == CalibrationArea::kPick
                             ? config_.move_service.pick_pitch_rad
                             : config_.move_service.place_pitch_rad;
    const double yaw = config_.move_service.pick_yaw_rad;
    if (pose != nullptr) {
      *pose = {xy.x, xy.y, safe_z, roll, pitch, yaw};
    }
    return true;
  }

  bool CallClearErr(std::string* error) {
    if (!clear_err_client_.waitForExistence(ros::Duration(5.0))) {
      if (error != nullptr) {
        *error = "service unavailable";
      }
      return false;
    }
    xarm_msgs::ClearErr service;
    if (!clear_err_client_.call(service)) {
      if (error != nullptr) {
        *error = "service call failed";
      }
      return false;
    }
    if (service.response.ret != 0) {
      if (error != nullptr) {
        *error = "ret=" + std::to_string(service.response.ret) +
                 " message=" + service.response.message;
      }
      return false;
    }
    return true;
  }

  bool CallMotionCtrlEnable(std::string* error) {
    if (!motion_ctrl_client_.waitForExistence(ros::Duration(5.0))) {
      if (error != nullptr) {
        *error = "service unavailable";
      }
      return false;
    }
    xarm_msgs::SetAxis service;
    service.request.id = 8;
    service.request.data = 1;
    if (!motion_ctrl_client_.call(service)) {
      if (error != nullptr) {
        *error = "service call failed";
      }
      return false;
    }
    if (service.response.ret != 0) {
      if (error != nullptr) {
        *error = "ret=" + std::to_string(service.response.ret) +
                 " message=" + service.response.message;
      }
      return false;
    }
    return true;
  }

  bool CallSetInt16(ros::ServiceClient* client,
                    int value,
                    std::string* error) {
    if (client == nullptr ||
        !client->waitForExistence(ros::Duration(5.0))) {
      if (error != nullptr) {
        *error = "service unavailable";
      }
      return false;
    }
    xarm_msgs::SetInt16 service;
    service.request.data = static_cast<int16_t>(value);
    if (!client->call(service)) {
      if (error != nullptr) {
        *error = "service call failed";
      }
      return false;
    }
    if (service.response.ret != 0) {
      if (error != nullptr) {
        *error = "ret=" + std::to_string(service.response.ret) +
                 " message=" + service.response.message;
      }
      return false;
    }
    return true;
  }

  bool CallMoveLineRaw(const std::array<double, 6>& pose,
                       std::string* error) {
    if (!move_client_.waitForExistence(ros::Duration(5.0))) {
      if (error != nullptr) {
        *error = "service unavailable";
      }
      return false;
    }
    xarm_msgs::Move service;
    for (double value : pose) {
      service.request.pose.push_back(static_cast<float>(value));
    }
    service.request.mvacc = static_cast<float>(config_.move_service.move_mvacc);
    service.request.mvvelo = static_cast<float>(config_.move_service.move_mvvelo);
    service.request.mvtime = static_cast<float>(config_.move_service.move_mvtime);
    service.request.mvradii = 0.0f;
    if (!move_client_.call(service)) {
      if (error != nullptr) {
        *error = "service call failed";
      }
      return false;
    }
    if (service.response.ret != 0) {
      if (error != nullptr) {
        *error = "ret=" + std::to_string(service.response.ret) +
                 " message=" + service.response.message;
      }
      return false;
    }
    return true;
  }

  bool CallMoveLine(const std::array<double, 6>& pose, std::string* error) {
    return calibration::ExecutePreparedXArmMove(
        [this](std::string* detail) { return CallClearErr(detail); },
        [this](std::string* detail) {
          return CallMotionCtrlEnable(detail);
        },
        [this](std::string* detail) {
          return CallSetInt16(&set_mode_client_, 0, detail);
        },
        [this](std::string* detail) {
          return CallSetInt16(&set_state_client_, 0, detail);
        },
        [this, &pose](std::string* detail) {
          return CallMoveLineRaw(pose, detail);
        },
        error);
  }

  bool CallGoHomeRaw(std::string* error) {
    if (!go_home_client_.waitForExistence(ros::Duration(5.0))) {
      if (error != nullptr) {
        *error = "go_home service unavailable";
      }
      return false;
    }
    xarm_msgs::Move service;
    service.request.mvvelo =
        static_cast<float>(config_.move_service.go_home_mvvelo);
    service.request.mvacc =
        static_cast<float>(config_.move_service.go_home_mvacc);
    service.request.mvtime =
        static_cast<float>(config_.move_service.go_home_mvtime);
    nh_.setParam(config_.move_service.wait_for_finish_param, true);
    if (!go_home_client_.call(service)) {
      if (error != nullptr) {
        *error = "go_home service call failed";
      }
      return false;
    }
    if (service.response.ret != 0) {
      if (error != nullptr) {
        *error = "ret=" + std::to_string(service.response.ret) +
                 " message=" + service.response.message;
      }
      return false;
    }
    return true;
  }

  bool CallGoHome(std::string* error) {
    return calibration::ExecutePreparedXArmMove(
        [this](std::string* detail) { return CallClearErr(detail); },
        [this](std::string* detail) {
          return CallMotionCtrlEnable(detail);
        },
        [this](std::string* detail) {
          return CallSetInt16(&set_mode_client_, 0, detail);
        },
        [this](std::string* detail) {
          return CallSetInt16(&set_state_client_, 0, detail);
        },
        [this](std::string* detail) { return CallGoHomeRaw(detail); },
        error);
  }

  bool WaitForFrameAfter(std::uint64_t sequence,
                         cv::Mat* frame,
                         std::string* error) {
    if (frame == nullptr) {
      if (error != nullptr) {
        *error = "INVALID_FRAME_OUTPUT";
      }
      return false;
    }
    std::unique_lock<std::mutex> lock(mutex_);
    const bool ready = fresh_frame_ready_.wait_for(
        lock, std::chrono::seconds(5),
        [this, sequence]() {
          return latest_frame_sequence_ > sequence && !latest_frame_.empty();
        });
    if (!ready) {
      if (error != nullptr) {
        *error = "CAMERA_TIMEOUT";
      }
      return false;
    }
    *frame = latest_frame_.clone();
    return true;
  }

  bool LatestCameraFrameFresh(std::string* error) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (latest_frame_.empty()) {
      if (error != nullptr) {
        *error = "CAMERA_FRAME_STALE";
      }
      return false;
    }
    const double age = (ros::Time::now() - latest_frame_time_).toSec();
    if (!std::isfinite(age) || age < 0.0 || age > 2.0) {
      if (error != nullptr) {
        *error = "CAMERA_FRAME_STALE";
      }
      return false;
    }
    return true;
  }

  bool MoveToStandby(std::array<double, 6>* target, std::string* error) {
    if (target == nullptr) {
      if (error != nullptr) {
        *error = "standby target pointer is null";
      }
      return false;
    }
    if (config_.execution.standby_pose.size() < target->size()) {
      if (error != nullptr) {
        *error = "execution.standby_pose needs 6 values";
      }
      return false;
    }
    for (std::size_t i = 0; i < target->size(); ++i) {
      (*target)[i] = config_.execution.standby_pose[i];
      if (!std::isfinite((*target)[i])) {
        if (error != nullptr) {
          *error = "execution.standby_pose contains non-finite value";
        }
        return false;
      }
    }
    return CallMoveLine(*target, error);
  }

  bool TrayVerificationRobotXY(const TrayVerificationState& state,
                               int grid_x,
                               int grid_y,
                               cv::Point2d* pixel,
                               cv::Point2d* robot_xy,
                               std::string* error) const {
    if (pixel == nullptr || robot_xy == nullptr) {
      if (error != nullptr) {
        *error = "tray verification output pointer is null";
      }
      return false;
    }
    if (!calibration::MapTrayGridPoint(state.grid, grid_x, grid_y,
                                       pixel, error)) {
      return false;
    }
    PlanarTransform2D pick_transform;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      pick_transform = config_.calibration.pick_transform;
    }
    *robot_xy = ApplyPlanarTransform(pick_transform, pixel->x, pixel->y);
    if (!IsFinitePoint(*robot_xy)) {
      if (error != nullptr) {
        *error = "pick_transform produced a non-finite tray point";
      }
      return false;
    }
    return true;
  }

  http::HttpResponse HandleMoveSelected(const http::HttpRequest& request) {
    CalibrationArea area;
    SessionPaths paths;
    std::string label;
    std::string error;
    if (!ResolveRequestTarget(request, &area, &paths, &label, &error)) {
      return JsonError(400, error, "bad_selection");
    }
    std::array<double, 6> current_pose{};
    if (!LatestPose(&current_pose, &error)) {
      return JsonError(400, error, "robot_feedback_missing");
    }
    SessionRow row;
    if (!FindSessionRow(paths, label, &row, &error)) {
      return JsonError(400, error, "row_missing");
    }
    const double safe_z =
        ParseDouble(Param(request, "safe_z", std::to_string(current_pose[2])))
            .value_or(current_pose[2]);
    std::array<double, 6> target{};
    if (!PredictTarget(area, row, safe_z, &target, &error)) {
      return JsonError(400, error, "prediction_failed");
    }
    if (!CallMoveLine(target, &error)) {
      return JsonError(500, error, "move_failed");
    }
    return JsonResponse("{\"target\":[" + NumJson(target[0]) + "," +
                            NumJson(target[1]) + "," + NumJson(target[2]) + "]}",
                        "moved selected point to safe height");
  }

  http::HttpResponse HandleMoveStandby() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      tray_verification_.safe_move_completed = false;
    }
    std::string error;
    std::array<double, 6> target{};
    if (!MoveToStandby(&target, &error)) {
      return JsonError(500, error, "move_failed");
    }
    return JsonResponse("{\"target\":[" + NumJson(target[0]) + "," +
                            NumJson(target[1]) + "," + NumJson(target[2]) + "," +
                            NumJson(target[3]) + "," + NumJson(target[4]) + "," +
                            NumJson(target[5]) + "]}",
                        "moved to standby pose");
  }

  http::HttpResponse HandleGoHome() {
    std::lock_guard<std::mutex> lifecycle_lock(xarm_lifecycle_mutex_);
    if (IsRunningPid(runtime_.pid)) {
      return JsonError(409, "运行流程仍在活动，不能并发回零",
                       "runtime_active");
    }
    RobotConnectionSnapshot connection;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      connection = xarm_connection_.Snapshot(
          ros::WallTime::now().toSec(), IsRunningPid(xarm_.pid),
          config_.robot.connect_timeout_sec,
          config_.robot.state_freshness_sec);
    }
    if (connection.phase != RobotConnectionPhase::kReady) {
      return JsonError(409, "机械臂尚未连接或反馈不新鲜，不能回零",
                       "robot_not_ready");
    }

    std::string error;
    if (!CallGoHome(&error)) {
      return JsonError(500, error, "go_home_failed");
    }
    return JsonResponse("{}", "机械臂已回零");
  }

  http::HttpResponse HandleTrayVerifyCapture() {
    std::unique_lock<std::mutex> request_lock(tray_verify_request_mutex_,
                                               std::try_to_lock);
    if (!request_lock.owns_lock()) {
      return JsonError(409, "tray verification action already running",
                       "TRAY_VERIFY_BUSY");
    }

    std::uint64_t generation = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      generation = ++tray_verification_.generation;
      tray_verification_.valid = false;
      tray_verification_.safe_move_completed = false;
      tray_verification_.grid = calibration::TrayGridResult();
      tray_verification_.captured_frame.release();
      latest_debug_.release();
    }

    std::array<double, 6> standby{};
    std::string error;
    if (!MoveToStandby(&standby, &error)) {
      std::lock_guard<std::mutex> lock(mutex_);
      tray_verification_.grid.status = "STANDBY_MOVE_FAILED";
      return JsonError(500, error, "STANDBY_MOVE_FAILED");
    }

    std::uint64_t sequence = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      sequence = latest_frame_sequence_;
    }
    cv::Mat frame;
    if (!WaitForFrameAfter(sequence, &frame, &error)) {
      std::lock_guard<std::mutex> lock(mutex_);
      tray_verification_.grid.status = error;
      return JsonError(422, "tray capture failed: " + error, error);
    }

    const calibration::TrayGridResult grid = calibration::DetectTrayGrid(frame);
    const cv::Mat debug = calibration::DrawTrayGridResult(frame, grid, 0, 0);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (generation != tray_verification_.generation) {
        return JsonError(409, "tray capture invalidated while detecting",
                         "STALE_TRAY_GENERATION");
      }
      tray_verification_.grid = grid;
      latest_debug_ = debug;
      if (grid.ok) {
        tray_verification_.valid = true;
        tray_verification_.captured_frame = frame;
        tray_verification_.selected_x = 0;
        tray_verification_.selected_y = 0;
      }
    }
    if (!grid.ok) {
      AddLog("tray_verify", "warn", "tray detection failed: " + grid.status);
      return JsonError(422, "tray detection failed: " + grid.status,
                       grid.status);
    }

    AddLog("tray_verify", "info", "tray captured: 140/140 points");
    std::ostringstream data;
    data << "{\"generation\":" << generation
         << ",\"points\":" << grid.points.size()
         << ",\"candidates\":" << grid.candidate_count
         << ",\"columns\":" << grid.columns
         << ",\"rows\":" << grid.rows
         << ",\"mean_x_spacing_px\":" << NumJson(grid.mean_x_spacing_px)
         << ",\"mean_y_spacing_px\":" << NumJson(grid.mean_y_spacing_px)
         << ",\"max_residual_px\":" << NumJson(grid.max_grid_residual_px)
         << ",\"selected\":[0,0]}";
    return JsonResponse(data.str(), "tray captured and detected");
  }

  http::HttpResponse HandleTrayVerifySelect(
      const http::HttpRequest& request) {
    std::unique_lock<std::mutex> request_lock(tray_verify_request_mutex_,
                                               std::try_to_lock);
    if (!request_lock.owns_lock()) {
      return JsonError(409, "tray verification action already running",
                       "TRAY_VERIFY_BUSY");
    }
    const auto generation = ParseUint64(Param(request, "generation"));
    const auto grid_x = ParseInt(Param(request, "grid_x"));
    const auto grid_y = ParseInt(Param(request, "grid_y"));
    if (!generation.has_value() || !grid_x.has_value() || !grid_y.has_value() ||
        *grid_x < 0 || *grid_x > 9 || *grid_y < 0 || *grid_y > 13) {
      return JsonError(400, "generation and grid coordinates are invalid",
                       "INVALID_TRAY_SELECTION");
    }

    TrayVerificationState state;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (*generation != tray_verification_.generation) {
        return JsonError(409, "tray capture generation is stale",
                         "STALE_TRAY_GENERATION");
      }
      if (!tray_verification_.valid) {
        return JsonError(409, "no valid tray capture", "NO_VALID_TRAY");
      }
      state = tray_verification_;
    }
    cv::Point2d pixel;
    cv::Point2d robot_xy;
    std::string error;
    if (!TrayVerificationRobotXY(state, *grid_x, *grid_y,
                                 &pixel, &robot_xy, &error)) {
      return JsonError(422, error, "TRAY_MAPPING_FAILED");
    }
    const cv::Mat debug = calibration::DrawTrayGridResult(
        state.captured_frame, state.grid, *grid_x, *grid_y);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (*generation != tray_verification_.generation ||
          !tray_verification_.valid) {
        return JsonError(409, "tray capture generation changed",
                         "STALE_TRAY_GENERATION");
      }
      tray_verification_.selected_x = *grid_x;
      tray_verification_.selected_y = *grid_y;
      tray_verification_.safe_move_completed = false;
      latest_debug_ = debug;
    }
    return JsonResponse(
        "{\"generation\":" + std::to_string(*generation) +
            ",\"selected\":[" + std::to_string(*grid_x) + "," +
            std::to_string(*grid_y) + "],\"pixel\":[" + NumJson(pixel.x) +
            "," + NumJson(pixel.y) + "]}",
        "tray point selected");
  }

  http::HttpResponse HandleTrayVerifyMoveSafe(
      const http::HttpRequest& request) {
    std::unique_lock<std::mutex> request_lock(tray_verify_request_mutex_,
                                               std::try_to_lock);
    if (!request_lock.owns_lock()) {
      return JsonError(409, "tray verification action already running",
                       "TRAY_VERIFY_BUSY");
    }
    const auto generation = ParseUint64(Param(request, "generation"));
    const auto grid_x = ParseInt(Param(request, "grid_x"));
    const auto grid_y = ParseInt(Param(request, "grid_y"));
    const auto safe_z = ParseDouble(Param(request, "safe_z"));
    const auto clearance = ParseDouble(Param(request, "clearance_mm"));
    if (!generation.has_value() || !grid_x.has_value() || !grid_y.has_value() ||
        !safe_z.has_value() || !clearance.has_value() || *clearance <= 0.0 ||
        *grid_x < 0 || *grid_x > 9 || *grid_y < 0 || *grid_y > 13) {
      return JsonError(400, "invalid tray safe-move parameters",
                       "INVALID_TRAY_MOVE");
    }
    TrayVerificationState state;
    HeightModel2D place_z_model;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (*generation != tray_verification_.generation) {
        return JsonError(409, "tray capture generation is stale",
                         "STALE_TRAY_GENERATION");
      }
      if (!tray_verification_.valid) {
        return JsonError(409, "no valid tray capture", "NO_VALID_TRAY");
      }
      if (*grid_x != tray_verification_.selected_x ||
          *grid_y != tray_verification_.selected_y) {
        return JsonError(409, "requested point is not the selected tray point",
                         "TRAY_SELECTION_CHANGED");
      }
      state = tray_verification_;
      place_z_model = config_.move_service.place_z_model;
      roll = config_.move_service.place_roll_rad;
      pitch = config_.move_service.place_pitch_rad;
      yaw = config_.move_service.pick_yaw_rad;
    }

    std::string error;
    if (!LatestCameraFrameFresh(&error)) {
      return JsonError(409, "camera frame is missing or stale", error);
    }

    cv::Point2d pixel;
    cv::Point2d robot_xy;
    if (!TrayVerificationRobotXY(state, *grid_x, *grid_y,
                                 &pixel, &robot_xy, &error)) {
      return JsonError(422, error, "TRAY_MAPPING_FAILED");
    }
    const double descend_z =
        EvaluateHeightModel(place_z_model, robot_xy.x, robot_xy.y) + *clearance;
    if (!std::isfinite(descend_z)) {
      return JsonError(422, "place height model produced a non-finite value",
                       "HEIGHT_MODEL_FAILED");
    }
    if (*safe_z <= descend_z) {
      return JsonError(400, "safe_z must be above the descent target",
                       "UNSAFE_SAFE_Z");
    }

    const std::array<double, 6> target{
        robot_xy.x, robot_xy.y, *safe_z, roll, pitch, yaw};
    if (!CallMoveLine(target, &error)) {
      return JsonError(500, error, "move_failed");
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (*generation != tray_verification_.generation ||
          !tray_verification_.valid ||
          *grid_x != tray_verification_.selected_x ||
          *grid_y != tray_verification_.selected_y) {
        return JsonError(409, "tray selection changed during motion",
                         "STALE_TRAY_GENERATION");
      }
      tray_verification_.safe_move_completed = true;
      tray_verification_.safe_x = *grid_x;
      tray_verification_.safe_y = *grid_y;
      tray_verification_.safe_z = *safe_z;
      tray_verification_.safe_robot_xy = robot_xy;
    }
    std::ostringstream data;
    data << "{\"generation\":" << *generation
         << ",\"grid\":[" << *grid_x << "," << *grid_y << "]"
         << ",\"pixel\":[" << NumJson(pixel.x) << "," << NumJson(pixel.y)
         << "],\"robot_xy\":[" << NumJson(robot_xy.x) << ","
         << NumJson(robot_xy.y) << "]"
         << ",\"target\":" << NumericArrayJson(target)
         << ",\"clearance_mm\":" << NumJson(*clearance)
         << ",\"descend_z\":" << NumJson(descend_z) << "}";
    return JsonResponse(data.str(), "moved to tray point safe height");
  }

  http::HttpResponse HandleTrayVerifyDescend(
      const http::HttpRequest& request) {
    std::unique_lock<std::mutex> request_lock(tray_verify_request_mutex_,
                                               std::try_to_lock);
    if (!request_lock.owns_lock()) {
      return JsonError(409, "tray verification action already running",
                       "TRAY_VERIFY_BUSY");
    }
    const auto generation = ParseUint64(Param(request, "generation"));
    const auto grid_x = ParseInt(Param(request, "grid_x"));
    const auto grid_y = ParseInt(Param(request, "grid_y"));
    const auto clearance = ParseDouble(Param(request, "clearance_mm"));
    if (!generation.has_value() || !grid_x.has_value() || !grid_y.has_value() ||
        !clearance.has_value() || *clearance <= 0.0 ||
        *grid_x < 0 || *grid_x > 9 || *grid_y < 0 || *grid_y > 13) {
      return JsonError(400, "invalid tray descent parameters",
                       "INVALID_TRAY_DESCENT");
    }
    TrayVerificationState state;
    HeightModel2D place_z_model;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (*generation != tray_verification_.generation) {
        return JsonError(409, "tray capture generation is stale",
                         "STALE_TRAY_GENERATION");
      }
      if (!tray_verification_.valid) {
        return JsonError(409, "no valid tray capture", "NO_VALID_TRAY");
      }
      if (!tray_verification_.safe_move_completed ||
          tray_verification_.safe_x != *grid_x ||
          tray_verification_.safe_y != *grid_y ||
          tray_verification_.selected_x != *grid_x ||
          tray_verification_.selected_y != *grid_y) {
        return JsonError(409, "safe-height move is required for this point",
                         "SAFE_MOVE_REQUIRED");
      }
      state = tray_verification_;
      place_z_model = config_.move_service.place_z_model;
      roll = config_.move_service.place_roll_rad;
      pitch = config_.move_service.place_pitch_rad;
      yaw = config_.move_service.pick_yaw_rad;
    }

    std::string error;
    if (!LatestCameraFrameFresh(&error)) {
      return JsonError(409, "camera frame is missing or stale", error);
    }

    cv::Point2d pixel;
    cv::Point2d robot_xy;
    if (!TrayVerificationRobotXY(state, *grid_x, *grid_y,
                                 &pixel, &robot_xy, &error)) {
      return JsonError(422, error, "TRAY_MAPPING_FAILED");
    }
    const double target_z =
        EvaluateHeightModel(place_z_model, robot_xy.x, robot_xy.y) + *clearance;
    if (!std::isfinite(target_z)) {
      return JsonError(422, "place height model produced a non-finite value",
                       "HEIGHT_MODEL_FAILED");
    }
    if (target_z >= state.safe_z) {
      return JsonError(400, "descent target must remain below safe_z",
                       "UNSAFE_DESCENT_TARGET");
    }
    const std::array<double, 6> target{
        robot_xy.x, robot_xy.y, target_z, roll, pitch, yaw};
    if (!CallMoveLine(target, &error)) {
      return JsonError(500, error, "move_failed");
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (*generation == tray_verification_.generation &&
          tray_verification_.selected_x == *grid_x &&
          tray_verification_.selected_y == *grid_y) {
        tray_verification_.safe_move_completed = false;
      }
    }
    std::ostringstream data;
    data << "{\"generation\":" << *generation
         << ",\"grid\":[" << *grid_x << "," << *grid_y << "]"
         << ",\"pixel\":[" << NumJson(pixel.x) << "," << NumJson(pixel.y)
         << "],\"robot_xy\":[" << NumJson(robot_xy.x) << ","
         << NumJson(robot_xy.y) << "]"
         << ",\"target\":" << NumericArrayJson(target)
         << ",\"clearance_mm\":" << NumJson(*clearance) << "}";
    return JsonResponse(data.str(), "descended to tray verification height");
  }

  http::HttpResponse HandleWriteCurrentPose(const http::HttpRequest& request) {
    CalibrationArea area;
    SessionPaths paths;
    std::string label;
    std::string error;
    if (!ResolveRequestTarget(request, &area, &paths, &label, &error)) {
      return JsonError(400, error, "bad_selection");
    }
    std::array<double, 6> pose{};
    if (!LatestPose(&pose, &error)) {
      return JsonError(400, error, "robot_feedback_missing");
    }
    if (!calibration::UpsertRobotPose(paths, label, pose, &error)) {
      return JsonError(500, error, "pose_write_failed");
    }
    MarkFitStale(area);
    return JsonResponse("{}", "current pose written");
  }

  void MarkFitStale(CalibrationArea area) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (area == CalibrationArea::kPick && pick_fit_.has_value()) {
      pick_fit_->stale = true;
    }
    if (area == CalibrationArea::kPlace && place_fit_.has_value()) {
      place_fit_->stale = true;
    }
  }

  http::HttpResponse HandleFit(CalibrationArea area,
                               const http::HttpRequest& request) {
    SessionPaths paths;
    std::string error;
    if (!CheckSession(area, Param(request, "session_id"), &paths, &error)) {
      return JsonError(400, error, "bad_session");
    }
    std::vector<SessionRow> rows;
    if (!calibration::LoadSessionRows(paths, &rows, &error)) {
      return JsonError(500, error, "load_pairs_failed");
    }
    std::vector<PlanarPair> pairs;
    for (const SessionRow& row : rows) {
      if (row.source_x.has_value() && row.source_y.has_value() &&
          row.robot_x.has_value() && row.robot_y.has_value()) {
        pairs.push_back(PlanarPair{row.label,
                                   cv::Point2d(*row.source_x, *row.source_y),
                                   cv::Point2d(*row.robot_x, *row.robot_y)});
      }
    }
    const std::string model_text = Param(request, "model");
    FitReport report;
    std::vector<PlanarCandidateReport> candidates;
    if (model_text.empty() || model_text == "auto") {
      BestPlanarFitReport best;
      if (!calibration::FitBestPlanar({PlanarModel::kAffine,
                                       PlanarModel::kHomography},
                                      pairs, &best, &error)) {
        return JsonError(400, error, "fit_failed");
      }
      report = best.selected;
      candidates = best.candidates;
    } else {
      const auto parsed = calibration::ParsePlanarModel(model_text);
      if (!parsed.has_value()) {
        return JsonError(400, "invalid model", "bad_model");
      }
      if (!calibration::FitPlanar(*parsed, pairs, &report, &error)) {
        return JsonError(400, error, "fit_failed");
      }
      PlanarCandidateReport candidate;
      candidate.model = *parsed;
      candidate.ok = true;
      candidate.report = report;
      candidate.score = calibration::FitScore(report);
      candidates.push_back(candidate);
    }
    FitCache cache;
    cache.area = area;
    cache.report = report;
    cache.candidates = candidates;
    cache.coefficients = calibration::FlattenCoefficients(report);
    cache.report_path = paths.fit_report;
    cache.stale = false;
    WriteFitReport(cache);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (area == CalibrationArea::kPick) {
        pick_fit_ = cache;
      } else {
        place_fit_ = cache;
      }
    }
    return JsonResponse(FitJson(cache), "fit complete");
  }

  std::string FitJson(const FitCache& cache) const {
    std::ostringstream out;
    out << "{\"model\":" << Q(calibration::PlanarModelName(cache.report.model))
        << ",\"valid_count\":" << cache.report.valid_count
        << ",\"training_rms\":" << NumJson(cache.report.training_rms)
        << ",\"training_max\":" << NumJson(cache.report.training_max)
        << ",\"leave_one_out_rms\":"
        << (cache.report.leave_one_out_rms.has_value()
                ? NumJson(*cache.report.leave_one_out_rms)
                : "null")
        << ",\"coefficients\":" << CoefficientsJson(cache.coefficients)
        << ",\"stale\":" << BoolJson(cache.stale)
        << ",\"report_path\":" << Q(cache.report_path.string())
        << ",\"candidates\":[";
    for (std::size_t i = 0; i < cache.candidates.size(); ++i) {
      const PlanarCandidateReport& candidate = cache.candidates[i];
      if (i > 0) {
        out << ",";
      }
      out << "{\"model\":" << Q(calibration::PlanarModelName(candidate.model))
          << ",\"ok\":" << BoolJson(candidate.ok)
          << ",\"score\":" << NumJson(candidate.score)
          << ",\"training_rms\":"
          << (candidate.ok ? NumJson(candidate.report.training_rms) : "null")
          << ",\"training_max\":"
          << (candidate.ok ? NumJson(candidate.report.training_max) : "null")
          << ",\"leave_one_out_rms\":"
          << (candidate.ok && candidate.report.leave_one_out_rms.has_value()
                  ? NumJson(*candidate.report.leave_one_out_rms)
                  : "null")
          << ",\"error\":" << Q(candidate.error) << "}";
    }
    out << "],\"residuals\":[";
    for (std::size_t i = 0; i < cache.report.residuals.size(); ++i) {
      const calibration::Residual& residual = cache.report.residuals[i];
      if (i > 0) {
        out << ",";
      }
      out << "{\"label\":" << Q(residual.label)
          << ",\"predicted_x\":" << NumJson(residual.predicted.x)
          << ",\"predicted_y\":" << NumJson(residual.predicted.y)
          << ",\"dx\":" << NumJson(residual.dx)
          << ",\"dy\":" << NumJson(residual.dy)
          << ",\"error\":" << NumJson(residual.error) << "}";
    }
    out << "]}";
    return out.str();
  }

  void WriteFitReport(const FitCache& cache) const {
    std::ofstream output(cache.report_path);
    if (output.is_open()) {
      output << FitJson(cache) << "\n";
    }
  }

  http::HttpResponse HandleRunStatus() {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool runtime_running = IsRunningPid(runtime_.pid);
    std::ostringstream out;
    out << "{\"runtime\":" << ProcessJson(runtime_, runtime_running)
        << ",\"manual_execution_approval_required\":"
        << BoolJson(runtime_running && runtime_manual_approval_required_)
        << ",\"defaults\":{\"robot_ip\":" << Q(config_.robot.ip_address)
        << ",\"color_exposure\":" << NumJson(config_.camera.color_exposure)
        << ",\"color_gain\":" << NumJson(config_.camera.color_gain)
        << "},\"config_path\":" << Q(app_config_path_) << "}";
    return JsonResponse(out.str());
  }

  std::string RunFieldValueJson(const std::string& path) const {
    const CameraConfig& c = config_.camera;
    const VisionConfig& v = config_.vision;
    const TopFaceRefineConfig& t = v.top_face_refine;
    const ExecutionConfig& e = config_.execution;
    const MoveServiceConfig& m = config_.move_service;
    const PathOptimizationConfig& p = config_.path_optimization;
    const TransferMotionConfig& transfer = config_.transfer_motion;
    const StrategyConfig& s = config_.strategy;

    if (path == "camera/color_exposure") return NumJson(c.color_exposure);
    if (path == "camera/color_gain") return NumJson(c.color_gain);
    if (path == "vision/mirror_image") return BoolJson(v.mirror_image);
    if (path == "vision/use_kmeans") return BoolJson(v.use_kmeans);
    if (path == "vision/kmeans_clusters") return std::to_string(v.kmeans_clusters);
    if (path == "vision/kmeans_attempts") return std::to_string(v.kmeans_attempts);
    if (path == "vision/erode_kernel_size") return std::to_string(v.erode_kernel_size);
    if (path == "vision/contour_min_area") return NumJson(v.contour_min_area);
    if (path == "vision/contour_max_area") return NumJson(v.contour_max_area);
    if (path == "vision/square_ratio_min") return NumJson(v.square_ratio_min);
    if (path == "vision/square_ratio_max") return NumJson(v.square_ratio_max);
    if (path == "vision/coded_ratio_min") return NumJson(v.coded_ratio_min);
    if (path == "vision/coded_ratio_max") return NumJson(v.coded_ratio_max);
    if (path == "vision/line_ratio_min") return NumJson(v.line_ratio_min);
    if (path == "vision/line_ratio_max") return NumJson(v.line_ratio_max);
    if (path == "vision/code_sample_margin_px") return std::to_string(v.code_sample_margin_px);
    if (path == "vision/code_sample_min_on_ratio") return NumJson(v.code_sample_min_on_ratio);
    if (path == "vision/code_decode_repair_enabled") return BoolJson(v.code_decode_repair_enabled);
    if (path == "vision/code_decode_max_hamming_distance") return std::to_string(v.code_decode_max_hamming_distance);
    if (path == "vision/top_face_refine/enabled") return BoolJson(t.enabled);
    if (path == "vision/top_face_refine/required") return BoolJson(t.required);
    if (path == "vision/top_face_refine/method") {
      return Q(t.method == TopFaceRefineMethod::kYolo ? "yolo" : "hsv");
    }
    if (path == "vision/top_face_refine/roi_expand_px") return std::to_string(t.roi_expand_px);
    if (path == "vision/top_face_refine/highlight_v_max") return std::to_string(t.highlight_v_max);
    if (path == "vision/top_face_refine/hist_h_bins") return std::to_string(t.hist_h_bins);
    if (path == "vision/top_face_refine/hist_s_bins") return std::to_string(t.hist_s_bins);
    if (path == "vision/top_face_refine/min_peak_pixels") return std::to_string(t.min_peak_pixels);
    if (path == "vision/top_face_refine/red_h_radius") return std::to_string(t.red_h_radius);
    if (path == "vision/top_face_refine/red_s_radius") return std::to_string(t.red_s_radius);
    if (path == "vision/top_face_refine/default_h_radius") return std::to_string(t.default_h_radius);
    if (path == "vision/top_face_refine/default_s_radius") return std::to_string(t.default_s_radius);
    if (path == "vision/top_face_refine/v_lower_radius") return std::to_string(t.v_lower_radius);
    if (path == "vision/top_face_refine/v_upper_radius") return std::to_string(t.v_upper_radius);
    if (path == "vision/top_face_refine/close_kernel") return std::to_string(t.close_kernel);
    if (path == "vision/top_face_refine/open_kernel") return std::to_string(t.open_kernel);
    if (path == "vision/top_face_refine/min_candidate_pixels") return std::to_string(t.min_candidate_pixels);
    if (path == "vision/top_face_refine/min_peak_ratio") return NumJson(t.min_peak_ratio);
    if (path == "vision/top_face_refine/min_largest_component_ratio") return NumJson(t.min_largest_component_ratio);
    if (path == "vision/top_face_refine/max_second_component_ratio") return NumJson(t.max_second_component_ratio);
    if (path == "vision/top_face_refine/max_center_shift_short_side_ratio") return NumJson(t.max_center_shift_short_side_ratio);
    if (path == "vision/top_face_refine/square_area_ratio_min") return NumJson(t.square_area_ratio_min);
    if (path == "vision/top_face_refine/square_area_ratio_max") return NumJson(t.square_area_ratio_max);
    if (path == "vision/top_face_refine/coded_area_ratio_min") return NumJson(t.coded_area_ratio_min);
    if (path == "vision/top_face_refine/coded_area_ratio_max") return NumJson(t.coded_area_ratio_max);
    if (path == "vision/top_face_refine/coded_shape_ratio_min") return NumJson(t.coded_shape_ratio_min);
    if (path == "vision/top_face_refine/coded_shape_ratio_max") return NumJson(t.coded_shape_ratio_max);
    if (path == "vision/top_face_refine/line_area_ratio_min") return NumJson(t.line_area_ratio_min);
    if (path == "vision/top_face_refine/line_area_ratio_max") return NumJson(t.line_area_ratio_max);
    if (path == "vision/top_face_refine/yolo/model_path") return Q(t.yolo.model_path);
    if (path == "vision/top_face_refine/yolo/service_name") return Q(t.yolo.service_name);
    if (path == "vision/top_face_refine/yolo/imgsz") return std::to_string(t.yolo.imgsz);
    if (path == "vision/top_face_refine/yolo/conf") return NumJson(t.yolo.conf);
    if (path == "vision/top_face_refine/yolo/roi_expand_px") return std::to_string(t.yolo.roi_expand_px);
    if (path == "vision/top_face_refine/yolo/fallback_to_hsv") return BoolJson(t.yolo.fallback_to_hsv);
    if (path == "vision/expected_total_targets") return std::to_string(v.expected_total_targets);
    if (path == "vision/save_debug_images") return BoolJson(v.save_debug_images);
    if (path == "execution/standby_pose") return NumericVectorJson(e.standby_pose);
    if (path == "execution/prepare_mvacc") return NumJson(e.prepare_mvacc);
    if (path == "execution/prepare_mvvelo") return NumJson(e.prepare_mvvelo);
    if (path == "execution/prepare_mvtime") return NumJson(e.prepare_mvtime);
    if (path == "execution/prepare_mvradii") return NumJson(e.prepare_mvradii);
    if (path == "execution/use_visual_tray") return BoolJson(e.use_visual_tray);
    if (path == "execution/use_manual_tray_corners")
      return BoolJson(e.use_manual_tray_corners);
    if (path == "execution/task_entry_mode") return Q(e.task_entry_mode);
    if (path == "execution/advanced_expected_total") return std::to_string(e.advanced_expected_total);
    if (path == "execution/advanced_color_order") return StringVectorJson(e.advanced_color_order);
    if (path == "execution/pick_x_offset_mm/yellow") return NumJson(e.yellow_pick_x_offset_mm);
    if (path == "execution/pick_x_offset_mm/purple") return NumJson(e.purple_pick_x_offset_mm);
    if (path == "execution/pick_x_offset_mm/green") return NumJson(e.green_pick_x_offset_mm);
    if (path == "execution/pick_x_offset_mm/blue") return NumJson(e.blue_pick_x_offset_mm);
    if (path == "execution/pick_x_offset_mm/orange") return NumJson(e.orange_pick_x_offset_mm);
    if (path == "execution/pick_x_offset_mm/brown") return NumJson(e.brown_pick_x_offset_mm);
    if (path == "execution/pick_x_offset_mm/red") return NumJson(e.red_pick_x_offset_mm);
    if (path == "move_service/up_height_mm") return NumJson(m.up_height_mm);
    if (path == "move_service/approach_height_delta_mm") return NumJson(m.approach_height_delta_mm);
    if (path == "move_service/move_mvacc") return NumJson(m.move_mvacc);
    if (path == "move_service/move_mvvelo") return NumJson(m.move_mvvelo);
    if (path == "move_service/move_mvtime") return NumJson(m.move_mvtime);
    if (path == "move_service/move_mvradii") return NumJson(m.move_mvradii);
    if (path == "move_service/suction_enabled") return BoolJson(m.suction_enabled);
    if (path == "move_service/suction_on_delay_sec") return NumJson(m.suction_on_delay_sec);
    if (path == "move_service/suction_settle_sec") return NumJson(m.suction_settle_sec);
    if (path == "move_service/suction_off_delay_sec") return NumJson(m.suction_off_delay_sec);
    if (path == "move_service/release_settle_sec") return NumJson(m.release_settle_sec);
    if (path == "move_service/place_release_above_enabled") return BoolJson(m.place_release_above_enabled);
    if (path == "move_service/place_release_above_delta_mm") return NumJson(m.place_release_above_delta_mm);
    if (path == "move_service/place_release_above_dwell_sec") return NumJson(m.place_release_above_dwell_sec);
    if (path == "move_service/pipelined_execution_enabled") return BoolJson(m.pipelined_execution_enabled);
    if (path == "move_service/pick_z_model/coefficients[last]") {
      return NumJson(m.pick_z_model.coefficients[HeightCoefficientCount(m.pick_z_model) - 1]);
    }
    if (path == "move_service/place_z_model/coefficients[last]") {
      return NumJson(m.place_z_model.coefficients[HeightCoefficientCount(m.place_z_model) - 1]);
    }
    if (path == "path_optimization/enabled") return BoolJson(p.enabled);
    if (path == "path_optimization/mode") return Q(p.mode);
    if (path == "path_optimization/translation_weight") return NumJson(p.translation_weight);
    if (path == "path_optimization/rotation_weight") return NumJson(p.rotation_weight);
    if (path == "path_optimization/translation_norm_mm") return NumJson(p.translation_norm_mm);
    if (path == "path_optimization/rotation_norm_rad") return NumJson(p.rotation_norm_rad);
    if (path == "transfer_motion/enabled") return BoolJson(transfer.enabled);
    if (path == "transfer_motion/preparation_ik_attempts") return std::to_string(transfer.preparation_ik_attempts);
    if (path == "transfer_motion/joint_speed_deg_s") return NumJson(transfer.joint_speed_deg_s);
    if (path == "transfer_motion/joint_acc_deg_s2") return NumJson(transfer.joint_acc_deg_s2);
    if (path == "transfer_motion/blend_radius_mm") return NumJson(transfer.blend_radius_mm);
    if (path == "transfer_motion/timeout_sec") return NumJson(transfer.timeout_sec);
    if (path == "transfer_motion/max_other_joint_jump_deg") return NumJson(transfer.max_other_joint_jump_deg);
    if (path == "transfer_motion/max_j6_jump_deg") return NumJson(transfer.max_j6_jump_deg);
    if (path == "required_strategy/mode") return Q(s.required_mode);
    if (path == "required_strategy/precomputed_plan_path") return Q(s.required_precomputed_plan_path);
    if (path == "required_strategy/min_colors_per_row") return std::to_string(s.required_min_colors_per_row);
    if (path == "required_strategy/verify_precomputed_plan") return BoolJson(s.required_verify_precomputed_plan);
    if (path == "required_strategy/fallback_to_support_first") return BoolJson(s.required_fallback_to_support_first);
    if (path == "advanced_strategy/mode") return Q(s.advanced_mode);
    if (path == "advanced_strategy/beam_width") return std::to_string(s.advanced_beam_width);
    if (path == "advanced_strategy/max_expand_per_state") return std::to_string(s.advanced_max_expand_per_state);
    if (path == "advanced_strategy/max_search_nodes") return std::to_string(s.advanced_max_search_nodes);
    if (path == "advanced_strategy/max_search_time_sec") return NumJson(s.advanced_max_search_time_sec);
    if (path == "advanced_strategy/fallback_to_support_first") return BoolJson(s.advanced_fallback_to_support_first);
    return "null";
  }

  std::string ZModelMetadataJson(const std::string& path) const {
    const HeightModel2D& model =
        path.find("pick_z_model") != std::string::npos
            ? config_.move_service.pick_z_model
            : config_.move_service.place_z_model;
    const std::size_t count = HeightCoefficientCount(model);
    return ",\"model_type\":" + Q(ToCString(model.type)) +
           ",\"coefficients\":" + NumericArrayJson(model.coefficients, count);
  }

  http::HttpResponse HandleRunConfig() {
    std::lock_guard<std::mutex> lock(mutex_);
    struct Field {
      std::string group;
      std::string path;
      std::string label;
      std::string help;
      std::vector<std::string> options;
    };
    const std::vector<Field> fields = {
        {"视觉基础", "vision/mirror_image", "软件镜像", "一般关闭；只有画面方向确实反了才打开。", {}},
        {"视觉基础", "vision/use_kmeans", "启用 kmeans", "用于预聚类；现场可开关对比边缘效果。", {}},
        {"视觉基础", "vision/kmeans_clusters", "kmeans 聚类数", "通常保持 3。", {}},
        {"视觉基础", "vision/kmeans_attempts", "kmeans 尝试次数", "越大越稳但更慢。", {}},
        {"视觉基础", "vision/erode_kernel_size", "腐蚀核大小", "越大轮廓越瘦；O/I 漏识别时先减小。", {}},
        {"视觉基础", "vision/contour_min_area", "轮廓最小面积", "太大容易过滤小块。", {}},
        {"视觉基础", "vision/contour_max_area", "轮廓最大面积", "太小容易过滤大块或粘连块。", {}},
        {"视觉基础", "vision/square_ratio_min", "方块长宽比下限", "影响 ORANGE 正方块识别。", {}},
        {"视觉基础", "vision/square_ratio_max", "方块长宽比上限", "影响 ORANGE 正方块识别。", {}},
        {"视觉基础", "vision/coded_ratio_min", "编码块长宽比下限", "影响 YELLOW/PURPLE/GREEN/BLUE/BROWN。", {}},
        {"视觉基础", "vision/coded_ratio_max", "编码块长宽比上限", "影响 YELLOW/PURPLE/GREEN/BLUE/BROWN。", {}},
        {"视觉基础", "vision/line_ratio_min", "长条长宽比下限", "影响 RED 长条。", {}},
        {"视觉基础", "vision/line_ratio_max", "长条长宽比上限", "影响 RED 长条。", {}},
        {"视觉基础", "vision/expected_total_targets", "期望识别总数", "必选任务当前应为 35。", {}},
        {"视觉基础", "vision/save_debug_images", "保存调试图", "打开后保存 annotated/mask，便于排查。", {}},
        {"内码识别", "vision/code_sample_margin_px", "内码采样边距", "越大越只看格子中心；框偏时可能漏。", {}},
        {"内码识别", "vision/code_sample_min_on_ratio", "内码点亮比例阈值", "越大越严格。", {}},
        {"内码识别", "vision/code_decode_repair_enabled", "启用内码修复", "允许小范围纠错。", {}},
        {"内码识别", "vision/code_decode_max_hamming_distance", "最大汉明距离", "越大越宽松，过大可能误认。", {}},
        {"顶面精修总控", "vision/top_face_refine/enabled", "启用顶面精修", "正式必选/进阶运行必须开启；关闭时仅可保存或做视觉预检。", {}},
        {"顶面精修总控", "vision/top_face_refine/required", "精修结果必须有效", "正式必选/进阶运行必须开启；开启后精修失败会拒绝该候选。", {}},
        {"顶面精修总控", "vision/top_face_refine/method", "顶面精修方式", "hsv 保留原调参路径；yolo 使用模型分割顶面，失败时可按配置回退 HSV。", {"hsv", "yolo"}},
        {"YOLO 顶面精修", "vision/top_face_refine/yolo/model_path", "YOLO 模型路径", "重新训练后在这里换 best.pt 路径；method=yolo 时必须填写。", {}},
        {"YOLO 顶面精修", "vision/top_face_refine/yolo/service_name", "YOLO 服务名", "默认 /letbe/yolo_top_face_refine。", {}},
        {"YOLO 顶面精修", "vision/top_face_refine/yolo/imgsz", "YOLO imgsz", "推理尺寸，默认 320。", {}},
        {"YOLO 顶面精修", "vision/top_face_refine/yolo/conf", "YOLO conf", "置信度阈值，范围 (0,1]。", {}},
        {"YOLO 顶面精修", "vision/top_face_refine/yolo/roi_expand_px", "YOLO ROI 外扩像素", "只影响 YOLO ROI；HSV ROI 仍使用原 roi_expand_px。", {}},
        {"YOLO 顶面精修", "vision/top_face_refine/yolo/fallback_to_hsv", "YOLO 失败回退 HSV", "开启后服务不可用/无 mask 时走 HSV；关闭后直接阻止候选。", {}},
        {"顶面 ROI 与直方图", "vision/top_face_refine/roi_expand_px", "ROI 外扩像素", "范围 0 到 4096；顶面被截断时增大，混入邻块时减小。", {}},
        {"顶面 ROI 与直方图", "vision/top_face_refine/highlight_v_max", "高光 V 上限", "1 到 255；降低可排除更亮的高光。", {}},
        {"顶面 ROI 与直方图", "vision/top_face_refine/hist_h_bins", "H 直方图分箱", "必须是 1 到 180 的整数。", {}},
        {"顶面 ROI 与直方图", "vision/top_face_refine/hist_s_bins", "S 直方图分箱", "必须是 1 到 256 的整数。", {}},
        {"顶面 HSV 半径", "vision/top_face_refine/red_h_radius", "RED H 半径", "RED 专用色相半径，范围 0 到 179。", {}},
        {"顶面 HSV 半径", "vision/top_face_refine/red_s_radius", "RED S 半径", "RED 专用饱和度半径，范围 0 到 255。", {}},
        {"顶面 HSV 半径", "vision/top_face_refine/default_h_radius", "默认 H 半径", "非 RED 颜色的色相半径，范围 0 到 179。", {}},
        {"顶面 HSV 半径", "vision/top_face_refine/default_s_radius", "默认 S 半径", "非 RED 颜色的饱和度半径，范围 0 到 255。", {}},
        {"顶面 HSV 半径", "vision/top_face_refine/v_lower_radius", "V 向下半径", "亮度峰值向下放宽量，范围 0 到 255。", {}},
        {"顶面 HSV 半径", "vision/top_face_refine/v_upper_radius", "V 向上半径", "亮度峰值向上放宽量，范围 0 到 255。", {}},
        {"顶面形态学", "vision/top_face_refine/close_kernel", "close 核", "必须为正奇数；增大可补断裂。", {}},
        {"顶面形态学", "vision/top_face_refine/open_kernel", "open 核", "必须为正奇数；增大可去小噪点。", {}},
        {"顶面候选门限", "vision/top_face_refine/min_candidate_pixels", "候选最小像素数", "必须为正整数。", {}},
        {"顶面候选门限", "vision/top_face_refine/min_peak_pixels", "峰值最小像素数", "必须为正整数。", {}},
        {"顶面候选门限", "vision/top_face_refine/min_peak_ratio", "峰值最小占比", "范围 0 到 1。", {}},
        {"顶面候选门限", "vision/top_face_refine/min_largest_component_ratio", "最大连通域最小占比", "范围 0 到 1。", {}},
        {"顶面候选门限", "vision/top_face_refine/max_second_component_ratio", "第二连通域最大占比", "范围 0 到 1。", {}},
        {"顶面候选门限", "vision/top_face_refine/max_center_shift_short_side_ratio", "中心偏移短边比例上限", "必须为有限正数。", {}},
        {"顶面面积模型", "vision/top_face_refine/square_area_ratio_min", "方块面积比例下限", "必须为有限正数且不大于上限。", {}},
        {"顶面面积模型", "vision/top_face_refine/square_area_ratio_max", "方块面积比例上限", "必须为有限数且不小于下限。", {}},
        {"顶面面积模型", "vision/top_face_refine/coded_area_ratio_min", "编码块面积比例下限", "必须为有限正数且不大于上限。", {}},
        {"顶面面积模型", "vision/top_face_refine/coded_area_ratio_max", "编码块面积比例上限", "必须为有限数且不小于下限。", {}},
        {"顶面形状模型", "vision/top_face_refine/coded_shape_ratio_min", "编码块精修长宽比下限", "仅用于 HSV 顶面精修验收；必须为有限正数且不大于上限，不改变粗识别比例。", {}},
        {"顶面形状模型", "vision/top_face_refine/coded_shape_ratio_max", "编码块精修长宽比上限", "仅用于 HSV 顶面精修验收；必须为有限数且不小于下限，不改变粗识别比例。", {}},
        {"顶面面积模型", "vision/top_face_refine/line_area_ratio_min", "长条面积比例下限", "必须为有限正数且不大于上限。", {}},
        {"顶面面积模型", "vision/top_face_refine/line_area_ratio_max", "长条面积比例上限", "必须为有限数且不小于下限。", {}},
        {"高位关节转运", "transfer_motion/enabled", "启用高位关节转运", "关闭时 Enter 后直接走原笛卡尔流程；开启时准备完成后需点击开始执行。", {}},
        {"高位关节转运", "transfer_motion/preparation_ik_attempts", "每步 IK 尝试次数", "范围 1–5；候选为空时该步自动回退笛卡尔。", {}},
        {"高位关节转运", "transfer_motion/joint_speed_deg_s", "关节转运速度", "六关节并行运动速度，范围大于 0 且不超过 120 度/秒。", {}},
        {"高位关节转运", "transfer_motion/joint_acc_deg_s2", "关节转运加速度", "单位度/秒²；先按空载阶梯验证。", {}},
        {"高位关节转运", "transfer_motion/blend_radius_mm", "关节—直线融合半径", "范围 0–25 毫米，默认 10；最终接触点始终按 0 半径精确停住。", {}},
        {"高位关节转运", "transfer_motion/timeout_sec", "融合转运超时", "从高位关节转运到最终接触的总超时；超时后持物停机并保持吸盘开启。", {}},
        {"高位关节转运", "transfer_motion/max_other_joint_jump_deg", "J1–J5 最大跳变", "相对抬升后实时状态的单关节最大变化。", {}},
        {"高位关节转运", "transfer_motion/max_j6_jump_deg", "J6 最大跳变", "范围不超过 180 度；优先选择最接近实时 J6 的等价表示。", {}},
        {"运动执行", "execution/standby_pose", "拍照位姿", "回到拍照位姿按钮使用这一组 x,y,z,roll,pitch,yaw。", {}},
        {"运动执行", "execution/prepare_mvacc", "准备移动加速度", "用于去拍照位姿。", {}},
        {"运动执行", "execution/prepare_mvvelo", "准备移动速度", "用于去拍照位姿。", {}},
        {"运动执行", "execution/prepare_mvtime", "准备移动时间", "通常保持 0。", {}},
        {"运动执行", "execution/prepare_mvradii", "准备移动半径", "用于去拍照位姿的圆滑半径。", {}},
        {"运动执行", "move_service/up_height_mm", "抬高高度", "抓取后和放置后抬起高度。", {}},
        {"运动执行", "move_service/approach_height_delta_mm", "接近高度差", "接近位比抬高高度再高多少。", {}},
        {"运动执行", "move_service/move_mvacc", "正式移动加速度", "正式抓放路径使用。", {}},
        {"运动执行", "move_service/move_mvvelo", "正式移动速度", "正式抓放路径使用。", {}},
        {"运动执行", "move_service/move_mvtime", "正式移动时间", "通常保持 0。", {}},
        {"运动执行", "move_service/move_mvradii", "正式移动半径", "正式抓放路径圆滑半径。", {}},
        {"运动执行", "move_service/pipelined_execution_enabled", "快速流水执行", "开启时安全高位段连续排队，抓取/放置接触点与最后一步仍等待；关闭时每个抬升段都停稳。", {}},
        {"运动执行", "move_service/suction_enabled", "吸盘启用", "关闭时仍走轨迹但不控制吸盘。", {}},
        {"运动执行", "move_service/suction_on_delay_sec", "吸盘开启延时", "吸上不稳时适当增大。", {}},
        {"运动执行", "move_service/suction_settle_sec", "吸附稳定等待", "刚吸上就滑时适当增大。", {}},
        {"运动执行", "move_service/suction_off_delay_sec", "吸盘关闭延时", "放下后仍带走时适当增大。", {}},
        {"运动执行", "move_service/release_settle_sec", "释放稳定等待", "放置后等待稳定的时间。", {}},
        {"运动执行", "move_service/place_release_above_enabled", "悬停释放", "打开后在放置 Z 上方释放。", {}},
        {"运动执行", "move_service/place_release_above_delta_mm", "悬停释放高度", "悬停释放时高出放置 Z 的距离。", {}},
        {"运动执行", "move_service/place_release_above_dwell_sec", "悬停释放等待", "悬停释放前等待时间。", {}},
        {"Z 模型偏移", "move_service/pick_z_model/coefficients[last]", "抓取 Z 整体偏移", "只改最后系数；调大整体抓取 Z 上移，调小下移。", {}},
        {"Z 模型偏移", "move_service/place_z_model/coefficients[last]", "放置 Z 整体偏移", "只改最后系数；调大整体放置 Z 上移，调小下移。", {}},
        {"策略与路径", "path_optimization/enabled", "路径优化启用", "只改变同色实物块选择顺序，不改变最终拼图。", {}},
        {"策略与路径", "path_optimization/mode", "路径模式", "正式模式通常为 assignment_only。", {"assignment_only", "legacy"}},
        {"策略与路径", "path_optimization/translation_weight", "平移权重", "越大越偏向少走直线距离。", {}},
        {"策略与路径", "path_optimization/rotation_weight", "旋转权重", "越大越偏向少转角度。", {}},
        {"策略与路径", "path_optimization/translation_norm_mm", "平移归一化", "用于路径代价归一化。", {}},
        {"策略与路径", "path_optimization/rotation_norm_rad", "旋转归一化", "用于路径代价归一化。", {}},
        {"策略与路径", "execution/pick_x_offset_mm/yellow", "YELLOW 抓取 X 偏移", "该颜色稳定吸点偏差时微调，单位 mm。", {}},
        {"策略与路径", "execution/pick_x_offset_mm/purple", "PURPLE 抓取 X 偏移", "该颜色稳定吸点偏差时微调，单位 mm。", {}},
        {"策略与路径", "execution/pick_x_offset_mm/green", "GREEN 抓取 X 偏移", "该颜色稳定吸点偏差时微调，单位 mm。", {}},
        {"策略与路径", "execution/pick_x_offset_mm/blue", "BLUE 抓取 X 偏移", "该颜色稳定吸点偏差时微调，单位 mm。", {}},
        {"策略与路径", "execution/pick_x_offset_mm/orange", "ORANGE 抓取 X 偏移", "该颜色稳定吸点偏差时微调，单位 mm。", {}},
        {"策略与路径", "execution/pick_x_offset_mm/brown", "BROWN 抓取 X 偏移", "该颜色稳定吸点偏差时微调，单位 mm。", {}},
        {"策略与路径", "execution/pick_x_offset_mm/red", "RED 抓取 X 偏移", "该颜色稳定吸点偏差时微调，单位 mm。", {}},
        {"必选策略", "required_strategy/mode", "必选策略模式", "precomputed_color_diversity 使用离线最优表，support_first 为旧逻辑。", {"precomputed_color_diversity", "support_first"}},
        {"必选策略", "required_strategy/precomputed_plan_path", "预计算方案路径", "留空时使用 t.txt 同目录下的 required_color_diversity_optimal_plan.txt。", {}},
        {"必选策略", "required_strategy/min_colors_per_row", "每行颜色达标数", "行内不同颜色数达到该值则计入加分行，当前目标为 4。", {}},
        {"必选策略", "required_strategy/verify_precomputed_plan", "验证预计算方案", "执行前检查步数、颜色数量、越界、重叠和支撑合法性。", {}},
        {"必选策略", "required_strategy/fallback_to_support_first", "失败回退旧逻辑", "预计算表不可用或不适配时回退 support_first。", {}},
        {"进阶搜索", "advanced_strategy/mode", "进阶策略模式", "row_fullness 追求满行，support_first 更接近旧逻辑。", {"row_fullness", "support_first"}},
        {"进阶搜索", "advanced_strategy/beam_width", "beam 宽度", "越大越充分但更慢。", {}},
        {"进阶搜索", "advanced_strategy/max_expand_per_state", "每状态最大扩展数", "越大搜索更充分但更慢。", {}},
        {"进阶搜索", "advanced_strategy/max_search_nodes", "最大搜索节点数", "限制搜索预算。", {}},
        {"进阶搜索", "advanced_strategy/max_search_time_sec", "最大搜索时间", "限制单次搜索秒数。", {}},
        {"进阶搜索", "advanced_strategy/fallback_to_support_first", "失败回退旧逻辑", "打开后 row_fullness 失败时回退 support_first。", {}},
    };

    std::ostringstream out;
    out << "{\"groups\":[";
    std::string current_group;
    bool first_group = true;
    bool first_field = true;
    for (const Field& field : fields) {
      if (field.group != current_group) {
        if (!current_group.empty()) {
          out << "]}";
        }
        if (!first_group) {
          out << ",";
        }
        first_group = false;
        first_field = true;
        current_group = field.group;
        out << "{\"title\":" << Q(field.group) << ",\"fields\":[";
      }
      if (!first_field) {
        out << ",";
      }
      first_field = false;
      const auto type = runtime_config_writer::ValueTypeForPath(field.path);
      out << "{\"path\":" << Q(field.path)
          << ",\"label\":" << Q(field.label)
          << ",\"type\":" << Q(type.has_value() ? ValueTypeJson(*type) : "string")
          << ",\"value\":" << RunFieldValueJson(field.path)
          << ",\"help\":" << Q(field.help);
      if (!field.options.empty()) {
        out << ",\"options\":" << StringVectorJson(field.options);
      }
      if (field.path.find("coefficients[last]") != std::string::npos) {
        out << ZModelMetadataJson(field.path);
      }
      out << "}";
    }
    if (!current_group.empty()) {
      out << "]}";
    }
    out << "],\"placement_source\":{\"use_visual_tray\":"
        << RunFieldValueJson("execution/use_visual_tray")
        << ",\"use_manual_tray_corners\":"
        << RunFieldValueJson("execution/use_manual_tray_corners") << "},"
        << "\"safety_policy\":{\"automatic_cartesian_fallback\":true},"
        << "\"advanced_colors\":["
        << "{\"token\":\"RED\",\"label\":\"红\"},"
        << "{\"token\":\"BROWN\",\"label\":\"棕\"},"
        << "{\"token\":\"YELLOW\",\"label\":\"黄\"},"
        << "{\"token\":\"PURPLE\",\"label\":\"紫\"},"
        << "{\"token\":\"GREEN\",\"label\":\"绿\"},"
        << "{\"token\":\"BLUE\",\"label\":\"蓝\"},"
        << "{\"token\":\"ORANGE\",\"label\":\"橙\"}],"
        << "\"advanced_defaults\":{\"expected_total\":"
        << config_.execution.advanced_expected_total
        << ",\"color_order\":"
        << StringVectorJson(config_.execution.advanced_color_order) << "},"
        << "\"camera_defaults\":{\"color_exposure\":"
        << RunFieldValueJson("camera/color_exposure")
        << ",\"color_gain\":" << RunFieldValueJson("camera/color_gain")
        << "},"
        << "\"config_path\":" << Q(app_config_path_) << "}";
    return JsonResponse(out.str());
  }

  bool ParseRunPatch(const std::string& path,
                     const std::string& text,
                     runtime_config_writer::ConfigPatch* patch,
                     std::string* error) const {
    const auto type = runtime_config_writer::ValueTypeForPath(path);
    if (!type.has_value()) {
      if (error != nullptr) {
        *error = "unsupported runtime config path: " + path;
      }
      return false;
    }
    runtime_config_writer::ConfigValue value;
    value.type = *type;
    switch (*type) {
      case runtime_config_writer::ValueType::kBool: {
        const auto parsed = ParseBoolStrict(text);
        if (!parsed.has_value()) {
          if (error != nullptr) *error = "invalid bool for " + path;
          return false;
        }
        value.bool_value = *parsed;
        break;
      }
      case runtime_config_writer::ValueType::kInt: {
        const auto parsed = ParseInt(text);
        if (!parsed.has_value()) {
          if (error != nullptr) *error = "invalid int for " + path;
          return false;
        }
        value.int_value = *parsed;
        break;
      }
      case runtime_config_writer::ValueType::kDouble: {
        const auto parsed = ParseDouble(text);
        if (!parsed.has_value()) {
          if (error != nullptr) *error = "invalid number for " + path;
          return false;
        }
        value.double_value = *parsed;
        break;
      }
      case runtime_config_writer::ValueType::kString:
        value.string_value = text;
        break;
      case runtime_config_writer::ValueType::kDoubleArray: {
        std::stringstream stream(text);
        std::string item;
        while (std::getline(stream, item, ',')) {
          const auto parsed = ParseDouble(TrimAscii(item));
          if (!parsed.has_value()) {
            if (error != nullptr) *error = "invalid number array for " + path;
            return false;
          }
          value.double_array.push_back(*parsed);
        }
        if (path == "execution/standby_pose" && value.double_array.size() != 6u) {
          if (error != nullptr) *error = "execution/standby_pose needs 6 values";
          return false;
        }
        break;
      }
      case runtime_config_writer::ValueType::kStringArray: {
        std::stringstream stream(text);
        std::string item;
        while (std::getline(stream, item, ',')) {
          item = TrimAscii(item);
          if (!item.empty()) {
            value.string_array.push_back(item);
          }
        }
        break;
      }
    }
    if (patch != nullptr) {
      patch->path = path;
      patch->value = value;
    }
    return true;
  }

  bool ApplyTopFaceRunPatch(
      const runtime_config_writer::ConfigPatch& patch,
      TopFaceRefineConfig* config,
      std::string* error) const {
    if (config == nullptr) {
      return false;
    }
    const std::string& path = patch.path;
    const runtime_config_writer::ConfigValue& value = patch.value;
    if (path == "vision/top_face_refine/enabled") config->enabled = value.bool_value;
    else if (path == "vision/top_face_refine/required") config->required = value.bool_value;
    else if (path == "vision/top_face_refine/method") {
      if (value.string_value == "hsv") {
        config->method = TopFaceRefineMethod::kHsv;
      } else if (value.string_value == "yolo") {
        config->method = TopFaceRefineMethod::kYolo;
      } else {
        if (error != nullptr) {
          *error = "vision/top_face_refine/method must be hsv or yolo";
        }
        return false;
      }
    }
    else if (path == "vision/top_face_refine/roi_expand_px") config->roi_expand_px = value.int_value;
    else if (path == "vision/top_face_refine/highlight_v_max") config->highlight_v_max = value.int_value;
    else if (path == "vision/top_face_refine/hist_h_bins") config->hist_h_bins = value.int_value;
    else if (path == "vision/top_face_refine/hist_s_bins") config->hist_s_bins = value.int_value;
    else if (path == "vision/top_face_refine/min_peak_pixels") config->min_peak_pixels = value.int_value;
    else if (path == "vision/top_face_refine/red_h_radius") config->red_h_radius = value.int_value;
    else if (path == "vision/top_face_refine/red_s_radius") config->red_s_radius = value.int_value;
    else if (path == "vision/top_face_refine/default_h_radius") config->default_h_radius = value.int_value;
    else if (path == "vision/top_face_refine/default_s_radius") config->default_s_radius = value.int_value;
    else if (path == "vision/top_face_refine/v_lower_radius") config->v_lower_radius = value.int_value;
    else if (path == "vision/top_face_refine/v_upper_radius") config->v_upper_radius = value.int_value;
    else if (path == "vision/top_face_refine/close_kernel") config->close_kernel = value.int_value;
    else if (path == "vision/top_face_refine/open_kernel") config->open_kernel = value.int_value;
    else if (path == "vision/top_face_refine/min_candidate_pixels") config->min_candidate_pixels = value.int_value;
    else if (path == "vision/top_face_refine/min_peak_ratio") config->min_peak_ratio = value.double_value;
    else if (path == "vision/top_face_refine/min_largest_component_ratio") config->min_largest_component_ratio = value.double_value;
    else if (path == "vision/top_face_refine/max_second_component_ratio") config->max_second_component_ratio = value.double_value;
    else if (path == "vision/top_face_refine/max_center_shift_short_side_ratio") config->max_center_shift_short_side_ratio = value.double_value;
    else if (path == "vision/top_face_refine/square_area_ratio_min") config->square_area_ratio_min = value.double_value;
    else if (path == "vision/top_face_refine/square_area_ratio_max") config->square_area_ratio_max = value.double_value;
    else if (path == "vision/top_face_refine/coded_area_ratio_min") config->coded_area_ratio_min = value.double_value;
    else if (path == "vision/top_face_refine/coded_area_ratio_max") config->coded_area_ratio_max = value.double_value;
    else if (path == "vision/top_face_refine/coded_shape_ratio_min") config->coded_shape_ratio_min = value.double_value;
    else if (path == "vision/top_face_refine/coded_shape_ratio_max") config->coded_shape_ratio_max = value.double_value;
    else if (path == "vision/top_face_refine/line_area_ratio_min") config->line_area_ratio_min = value.double_value;
    else if (path == "vision/top_face_refine/line_area_ratio_max") config->line_area_ratio_max = value.double_value;
    else if (path == "vision/top_face_refine/yolo/model_path") config->yolo.model_path = value.string_value;
    else if (path == "vision/top_face_refine/yolo/service_name") config->yolo.service_name = value.string_value;
    else if (path == "vision/top_face_refine/yolo/imgsz") config->yolo.imgsz = value.int_value;
    else if (path == "vision/top_face_refine/yolo/conf") config->yolo.conf = value.double_value;
    else if (path == "vision/top_face_refine/yolo/roi_expand_px") config->yolo.roi_expand_px = value.int_value;
    else if (path == "vision/top_face_refine/yolo/fallback_to_hsv") config->yolo.fallback_to_hsv = value.bool_value;
    else {
      if (error != nullptr) {
        *error = "unsupported top-face config path: " + path;
      }
      return false;
    }
    return true;
  }

  bool ValidateRunPatches(
      const std::vector<runtime_config_writer::ConfigPatch>& patches,
      std::string* error) const {
    TopFaceRefineConfig top_face;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      top_face = config_.vision.top_face_refine;
    }
    for (const runtime_config_writer::ConfigPatch& patch : patches) {
      if ((patch.path == "camera/color_exposure" ||
           patch.path == "camera/color_gain") &&
          (!std::isfinite(patch.value.double_value) ||
           patch.value.double_value < 0.0)) {
        if (error != nullptr) {
          *error = patch.path + " must be a finite non-negative number";
        }
        return false;
      }
      if (patch.path.rfind("vision/top_face_refine/", 0) == 0 &&
          !ApplyTopFaceRunPatch(patch, &top_face, error)) {
        return false;
      }
    }
    if (top_face.required && !top_face.enabled) {
      if (error != nullptr) {
        *error =
            "vision/top_face_refine/required=true requires enabled=true";
      }
      return false;
    }
    return ValidateTopFaceRefineConfig(top_face, error);
  }

  bool ValidateFormalRunPatches(
      const std::vector<runtime_config_writer::ConfigPatch>& patches,
      std::string* error) const {
    TopFaceRefineConfig top_face;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      top_face = config_.vision.top_face_refine;
    }
    for (const runtime_config_writer::ConfigPatch& patch : patches) {
      if (patch.path.rfind("vision/top_face_refine/", 0) == 0 &&
          !ApplyTopFaceRunPatch(patch, &top_face, error)) {
        return false;
      }
    }
    if (!top_face.enabled || !top_face.required) {
      if (error != nullptr) {
        *error =
            "formal run requires vision/top_face_refine enabled=true and required=true";
      }
      return false;
    }
    return true;
  }

  bool PatchesFromForm(const std::map<std::string, std::string>& form,
                       std::vector<runtime_config_writer::ConfigPatch>* patches,
                       AppConfig* validated_config,
                       std::string* error) const {
    if (patches == nullptr || validated_config == nullptr) {
      return false;
    }
    patches->clear();
    for (const auto& entry : form) {
      runtime_config_writer::ConfigPatch patch;
      if (!ParseRunPatch(entry.first, entry.second, &patch, error)) {
        return false;
      }
      patches->push_back(patch);
    }
    if (!ValidateRunPatches(*patches, error)) {
      return false;
    }
    return ValidateCandidateRunConfig(*patches, validated_config, error);
  }

  void ApplyRunPatchToNodeHandle(
      ros::NodeHandle* node,
      const AppConfig& base_config,
      const runtime_config_writer::ConfigPatch& patch) const {
    if (node == nullptr) {
      return;
    }
    using runtime_config_writer::ValueType;
    const std::string& path = patch.path;
    const runtime_config_writer::ConfigValue& value = patch.value;
    if (path == "move_service/pick_z_model/coefficients[last]") {
      std::vector<double> coefficients;
      const std::size_t count =
          HeightCoefficientCount(base_config.move_service.pick_z_model);
      coefficients.reserve(count);
      for (std::size_t i = 0; i < count; ++i) {
        coefficients.push_back(
            base_config.move_service.pick_z_model.coefficients[i]);
      }
      coefficients.back() = value.double_value;
      node->setParam("move_service/pick_z_model/coefficients", coefficients);
      return;
    }
    if (path == "move_service/place_z_model/coefficients[last]") {
      std::vector<double> coefficients;
      const std::size_t count =
          HeightCoefficientCount(base_config.move_service.place_z_model);
      coefficients.reserve(count);
      for (std::size_t i = 0; i < count; ++i) {
        coefficients.push_back(
            base_config.move_service.place_z_model.coefficients[i]);
      }
      coefficients.back() = value.double_value;
      node->setParam("move_service/place_z_model/coefficients", coefficients);
      return;
    }
    switch (value.type) {
      case ValueType::kBool:
        node->setParam(path, value.bool_value);
        break;
      case ValueType::kInt:
        node->setParam(path, value.int_value);
        break;
      case ValueType::kDouble:
        node->setParam(path, value.double_value);
        break;
      case ValueType::kString:
        node->setParam(path, value.string_value);
        break;
      case ValueType::kDoubleArray:
        node->setParam(path, value.double_array);
        break;
      case ValueType::kStringArray:
        node->setParam(path, value.string_array);
        break;
    }
  }

  bool ValidateCandidateRunConfig(
      const std::vector<runtime_config_writer::ConfigPatch>& patches,
      AppConfig* validated_config,
      std::string* error) const {
    if (validated_config == nullptr) {
      return false;
    }
    AppConfig candidate;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      candidate = config_;
    }

    const std::string validation_namespace = "run_config_validation";
    pnh_.deleteParam(validation_namespace);
    ros::NodeHandle validation_nh(pnh_, validation_namespace);
    for (const runtime_config_writer::ConfigPatch& patch : patches) {
      ApplyRunPatchToNodeHandle(&validation_nh, candidate, patch);
    }
    const bool valid = LoadConfig(validation_nh, &candidate, error);
    pnh_.deleteParam(validation_namespace);
    if (!valid) {
      return false;
    }
    *validated_config = candidate;
    return true;
  }

  bool SaveRunConfigPatches(
      const std::vector<runtime_config_writer::ConfigPatch>& patches,
      const AppConfig& validated_config,
      runtime_config_writer::ConfigWriteResult* result,
      std::string* error) {
    if (!runtime_config_writer::WriteRuntimeConfig(app_config_path_, patches,
                                                   NowStamp(), result, error)) {
      return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    for (const runtime_config_writer::ConfigPatch& patch : patches) {
      ApplyRunPatchToNodeHandle(&pnh_, config_, patch);
    }
    config_ = validated_config;
    return true;
  }

  http::HttpResponse HandleRunConfigSave(const http::HttpRequest& request) {
    std::lock_guard<std::mutex> transaction_lock(
        run_config_transaction_mutex_);
    std::vector<runtime_config_writer::ConfigPatch> patches;
    AppConfig validated_config;
    std::string error;
    if (!PatchesFromForm(request.form, &patches, &validated_config, &error)) {
      return JsonError(400, error, "bad_config_patch");
    }
    runtime_config_writer::ConfigWriteResult result;
    if (!SaveRunConfigPatches(patches, validated_config, &result, &error)) {
      return JsonError(500, error, "config_write_failed");
    }
    AddLog("config", "info", "runtime config saved, backup=" +
                             result.backup_path.string());
    return JsonResponse("{\"backup_path\":" + Q(result.backup_path.string()) +
                            "}",
                        "runtime config saved");
  }

  std::string AdvancedOrderLaunchArg(const std::string& csv) const {
    std::stringstream stream(csv);
    std::string item;
    std::ostringstream out;
    out << "[";
    bool first = true;
    while (std::getline(stream, item, ',')) {
      item = TrimAscii(item);
      if (item.empty()) {
        continue;
      }
      if (!first) {
        out << ", ";
      }
      first = false;
      out << item;
    }
    out << "]";
    return out.str();
  }

  http::HttpResponse HandleRunStart(const http::HttpRequest& request,
                                    const std::string& mode) {
    std::lock_guard<std::mutex> transaction_lock(
        run_config_transaction_mutex_);
    std::unique_lock<std::mutex> xarm_lifecycle_lock(
        xarm_lifecycle_mutex_, std::defer_lock);
    if (IsRunningPid(runtime_.pid)) {
      return JsonError(400, "运行进程已在执行，请先停止运行", "runtime_running");
    }
    if (mode != "vision_check") {
      xarm_lifecycle_lock.lock();
      RobotConnectionSnapshot connection;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        connection = xarm_connection_.Snapshot(
            ros::WallTime::now().toSec(), IsRunningPid(xarm_.pid),
            config_.robot.connect_timeout_sec,
            config_.robot.state_freshness_sec);
      }
      if (connection.phase != RobotConnectionPhase::kReady) {
        return JsonError(409, "机械臂尚未收到新鲜反馈，不能正式运行",
                         "robot_not_ready");
      }
      if (!connection.calibration_confirmed) {
        return JsonError(409, "请先确认当前标定适用于已连接机械臂",
                         "calibration_not_confirmed");
      }
    }

    std::map<std::string, std::string> form = request.form;
    form.erase("manual_labelme_path");
    fs::path manual_labelme_path;
    if (mode == "manual_required" || mode == "manual_advanced") {
      std::string path_error;
      if (!ResolveManualDraftJson(Param(request, "manual_labelme_path", ""),
                                  &manual_labelme_path, &path_error)) {
        return JsonError(400, path_error, "bad_labelme_path");
      }
    }

    if (mode == "required" || mode == "vision_check" ||
        mode == "manual_required") {
      form["execution/task_entry_mode"] = "required";
      form["execution/advanced_expected_total"] = "0";
      form["execution/advanced_color_order"] = "";
    } else if (mode == "advanced" || mode == "manual_advanced") {
      form["execution/task_entry_mode"] = "advanced";
      const auto total = ParseInt(form["execution/advanced_expected_total"]);
      if (!total.has_value() || *total < 1 || *total > 35) {
        return JsonError(400, "进阶目标数量必须是 1 到 35", "bad_advanced_total");
      }
      if (AdvancedOrderLaunchArg(form["execution/advanced_color_order"]) == "[]") {
        return JsonError(400, "进阶颜色顺序不能为空", "bad_advanced_order");
      }
    }

    std::vector<runtime_config_writer::ConfigPatch> patches;
    AppConfig validated_config;
    std::string error;
    if (!PatchesFromForm(form, &patches, &validated_config, &error)) {
      return JsonError(400, error, "bad_config_patch");
    }
    if (mode != "vision_check" &&
        !ValidateFormalRunPatches(patches, &error)) {
      return JsonError(400, error, "formal_refinement_required");
    }
    runtime_config_writer::ConfigWriteResult result;
    if (!SaveRunConfigPatches(patches, validated_config, &result, &error)) {
      return JsonError(500, error, "config_write_failed");
    }

    std::ostringstream command;
    command << "roslaunch letbe full_system.launch "
            << "app_config_path:=" << ShellQuote(app_config_path_) << " "
            << "wait_for_vision_window_confirm:=true "
            << "go_home_before_vision:=false ";
    if (mode == "advanced" || mode == "manual_advanced") {
      command << "task_entry_mode:=advanced dry_run:=false "
              << "advanced_expected_total:="
              << form["execution/advanced_expected_total"] << " "
              << "advanced_color_order:="
              << ShellQuote(AdvancedOrderLaunchArg(
                     form["execution/advanced_color_order"]));
    } else {
      command << "task_entry_mode:=required "
              << "dry_run:=" << (mode == "vision_check" ? "true" : "false");
    }
    if (mode == "manual_required" || mode == "manual_advanced") {
      command << " manual_labelme_path:="
              << ShellQuote(manual_labelme_path.string());
    }

    if (!StartProcess(&runtime_, command.str(), &error)) {
      return JsonError(400, error, "process_start_failed");
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      runtime_manual_approval_required_ =
          ManualExecutionApprovalRequired(
              mode == "vision_check", validated_config.transfer_motion);
    }
    AddLog("runtime", "info", "started " + mode + ", backup=" +
                              result.backup_path.string());
    return JsonResponse("{\"backup_path\":" + Q(result.backup_path.string()) +
                            ",\"mode\":" + Q(mode) + "}",
                        "runtime started");
  }

  http::HttpResponse HandleAuthorizeExecution() {
    if (!IsRunningPid(runtime_.pid)) {
      return JsonError(409, "当前没有活动的正式运行流程",
                       "runtime_not_running");
    }
    if (!authorize_execution_client_.waitForExistence(ros::Duration(2.0))) {
      return JsonError(503, "规划器执行授权服务不可用",
                       "authorization_service_unavailable");
    }
    std_srvs::Trigger service;
    if (!authorize_execution_client_.call(service)) {
      return JsonError(503, "调用规划器执行授权服务失败",
                       "authorization_call_failed");
    }
    if (!service.response.success) {
      return JsonError(409, service.response.message,
                       "execution_not_awaiting_authorization");
    }
    return JsonResponse("{}", service.response.message);
  }

  http::HttpResponse HandleWriteConfig(const http::HttpRequest& request) {
    std::lock_guard<std::mutex> transaction_lock(
        run_config_transaction_mutex_);
    const auto area = ParseArea(Param(request, "area"));
    if (!area.has_value()) {
      return JsonError(400, "area required", "bad_request");
    }
    FitCache cache;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const std::optional<FitCache>& source =
          *area == CalibrationArea::kPick ? pick_fit_ : place_fit_;
      if (!source.has_value()) {
        return JsonError(400, "no fit result", "no_fit");
      }
      cache = *source;
    }
    if (cache.stale) {
      return JsonError(400, "fit result is stale", "stale_fit");
    }

    calibration::TransformWriteResult result;
    std::string error;
    if (!calibration::WriteTransformToConfig(app_config_path_, TransformName(*area),
                                             cache.report.model, cache.coefficients,
                                             NowStamp(), &result, &error)) {
      return JsonError(500, error, "config_write_failed");
    }
    ApplyFitToRuntimeConfig(*area, cache);
    AddLog("config", "info", "wrote " + TransformName(*area) +
                             ", backup=" + result.backup_path.string());
    return JsonResponse("{\"backup_path\":" + Q(result.backup_path.string()) +
                            "}",
                        "config written");
  }

  void ApplyFitToRuntimeConfig(CalibrationArea area, const FitCache& cache) {
    PlanarTransform2D transform;
    transform.type = cache.report.model == PlanarModel::kHomography
                         ? PlanarTransformType::kHomography
                         : PlanarTransformType::kAffine;
    transform.coefficients = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    for (std::size_t i = 0; i < cache.coefficients.size() &&
                            i < transform.coefficients.size(); ++i) {
      transform.coefficients[i] = cache.coefficients[i];
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (area == CalibrationArea::kPick) {
      config_.calibration.pick_transform = transform;
    } else {
      config_.calibration.place_transform = transform;
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_sub_;
  image_transport::Subscriber annotated_sub_;
  ros::Subscriber xarm_state_sub_;
  ros::Subscriber planning_status_sub_;
  ros::Subscriber execution_status_sub_;
  ros::ServiceClient move_client_;
  ros::ServiceClient go_home_client_;
  ros::ServiceClient authorize_execution_client_;
  ros::ServiceClient clear_err_client_;
  ros::ServiceClient motion_ctrl_client_;
  ros::ServiceClient set_mode_client_;
  ros::ServiceClient set_state_client_;
  AppConfig config_;

  std::string workspace_root_;
  std::string web_root_;
  std::string bd_rect_root_;
  std::string app_config_path_;
  int http_port_ = 8088;

  http::SimpleHttpServer server_;

  mutable std::mutex mutex_;
  std::mutex xarm_lifecycle_mutex_;
  std::condition_variable xarm_feedback_ready_;
  std::mutex tray_verify_request_mutex_;
  std::condition_variable fresh_frame_ready_;
  std::mutex circle_request_mutex_;
  std::condition_variable circle_frames_ready_;
  static constexpr std::size_t kCircleFrameCount = 15;
  bool circle_capture_active_ = false;
  bool runtime_manual_approval_required_ = false;
  std::vector<cv::Mat> circle_capture_frames_;
  std::mutex run_config_transaction_mutex_;
  cv::Mat latest_frame_;
  cv::Mat latest_debug_;
  cv::Mat latest_pick_preview_;
  std::uint64_t latest_frame_sequence_ = 0;
  ros::Time latest_frame_time_;
  ros::Time latest_pose_time_;
  std::array<double, 6> latest_pose_{0.0, 0.0, 0.0, 3.14, 0.0, 0.0};
  std::array<double, 6> latest_joint_angles_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  bool have_pose_ = false;
  bool have_joint_angles_ = false;
  RobotStateSnapshot latest_robot_state_;
  ExecutionStatusView latest_planning_status_;
  ExecutionStatusView latest_execution_status_;
  std::uint64_t xarm_feedback_generation_ = 0;
  RobotConnectionTracker xarm_connection_;
  TrayVerificationState tray_verification_;

  ProcessInfo camera_;
  ProcessInfo rectified_;
  ProcessInfo xarm_;
  ProcessInfo runtime_;
  std::optional<SessionPaths> pick_session_;
  std::optional<SessionPaths> place_session_;
  Selection selection_;
  std::optional<FitCache> pick_fit_;
  std::optional<FitCache> place_fit_;
  std::vector<LogEntry> logs_;
};

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "calibration_ui_node");
  letbe::CalibrationUiNode node;
  if (!node.Init()) {
    return 1;
  }
  node.Spin();
  return 0;
}
