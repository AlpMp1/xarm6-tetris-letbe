#include <algorithm>
#include <atomic>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/imgcodecs.hpp>
#include <orbbec_camera/GetBool.h>
#include <orbbec_camera/GetInt32.h>
#include <orbbec_camera/SetInt32.h>
#include <ros/package.h>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <std_srvs/SetBool.h>

#include "letbe/block_dataset_store.h"
#include "letbe/color_camera_control.h"
#include "letbe/dataset_capture_gate.h"
#include "letbe/dataset_frame_buffer.h"
#include "letbe/runtime_config.h"
#include "letbe/simple_http_server.h"
#include "letbe/vision_pipeline.h"

namespace letbe {
namespace {

namespace fs = std::filesystem;

std::string JsonEscape(const std::string& value) {
  std::string escaped;
  for (const char ch : value) {
    if (ch == '"') escaped += "\\\"";
    else if (ch == '\\') escaped += "\\\\";
    else if (ch == '\n') escaped += "\\n";
    else if (ch == '\r') escaped += "\\r";
    else if (ch == '\t') escaped += "\\t";
    else escaped.push_back(ch);
  }
  return escaped;
}

http::HttpResponse JsonResponse(int status, bool ok,
                                const std::string& message,
                                const std::string& data,
                                const std::string& error_code = "") {
  http::HttpResponse response;
  response.status = status;
  response.body = "{\"ok\":" + std::string(ok ? "true" : "false") +
                  ",\"message\":\"" + JsonEscape(message) +
                  "\",\"data\":" + (data.empty() ? "{}" : data) +
                  ",\"error_code\":\"" + JsonEscape(error_code) + "\"}";
  return response;
}

bool ReadFile(const fs::path& path, std::string* contents) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) return false;
  std::ostringstream out;
  out << stream.rdbuf();
  *contents = out.str();
  return stream.good() || stream.eof();
}

bool FormBool(const std::map<std::string, std::string>& form,
              const std::string& key, bool fallback) {
  const auto it = form.find(key);
  if (it == form.end()) return fallback;
  return it->second == "true" || it->second == "1" || it->second == "on";
}

int FormInt(const std::map<std::string, std::string>& form,
            const std::string& key, int fallback) {
  const auto it = form.find(key);
  if (it == form.end()) return fallback;
  try { return std::stoi(it->second); } catch (...) { return fallback; }
}

std::string LocalTimestamp(std::int64_t* epoch_ms) {
  const auto now = std::chrono::system_clock::now();
  *epoch_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                  now.time_since_epoch()).count();
  const std::time_t time = std::chrono::system_clock::to_time_t(now);
  std::tm local{};
  localtime_r(&time, &local);
  char buffer[64];
  std::strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%S%z", &local);
  std::string result(buffer);
  if (result.size() >= 5) result.insert(result.size() - 2, ":");
  return result;
}

class BlockDatasetCaptureNode {
 public:
  BlockDatasetCaptureNode()
      : nh_(), pnh_("~"), image_transport_(nh_),
        gate_(LoadGateConfig()), store_(LoadStoreOptions()) {}

  bool Init() {
    pnh_.param("http_port", http_port_, 8090);
    pnh_.param("output_root", output_root_,
               std::string("~/letbe_datasets/block_top"));
    pnh_.param("web_root", web_root_,
               ros::package::getPath("letbe") + "/web/block_dataset_capture");
    pnh_.param("camera/color_image_topic", image_topic_,
               std::string("/camera/color/image_rect_color"));
    pnh_.param("camera/color_exposure", baseline_.exposure, 25);
    pnh_.param("camera/color_gain", baseline_.gain, 15);
    pnh_.param("baseline_auto_white_balance",
               baseline_.auto_white_balance, true);
    pnh_.param("baseline_white_balance", baseline_.white_balance, 4600);
    pnh_.param("timezone", timezone_, std::string("Asia/Shanghai"));
    pnh_.param("vision_preview_fps", vision_preview_fps_, 3.0);

    std::string error;
    if (!store_.Open(output_root_, &error)) {
      ROS_ERROR_STREAM("cannot open dataset root: " << error);
      return false;
    }
    if (LoadConfig(pnh_, &app_config_, &error)) {
      pipeline_ = std::make_unique<VisionPipeline>(app_config_);
      if (!pipeline_->Initialize(&error)) {
        ROS_WARN_STREAM("vision preview unavailable: " << error);
        pipeline_.reset();
      }
    } else {
      ROS_WARN_STREAM("vision preview config unavailable: " << error);
    }

    BuildCameraController();
    image_sub_ = image_transport_.subscribe(
        image_topic_, 1, &BlockDatasetCaptureNode::ImageCallback, this);
    camera_timer_ = nh_.createWallTimer(
        ros::WallDuration(1.0), &BlockDatasetCaptureNode::CameraTimer, this);
    vision_timer_ = nh_.createWallTimer(
        ros::WallDuration(1.0 / std::max(0.2, vision_preview_fps_)),
        &BlockDatasetCaptureNode::VisionTimer, this);

    if (!server_.Start(http_port_,
                       [this](const auto& request) { return Handle(request); },
                       &error)) {
      ROS_ERROR_STREAM("cannot start capture web server: " << error);
      return false;
    }
    ROS_INFO_STREAM("block dataset capture: http://127.0.0.1:" << http_port_);
    ROS_INFO_STREAM("clean source topic: " << image_topic_);
    ROS_INFO_STREAM("output root: " << store_.status().root);
    return true;
  }

 private:
  DatasetCaptureGateConfig LoadGateConfig() {
    DatasetCaptureGateConfig config;
    int frames = 10;
    pnh_.param("settle_frames", frames, 10);
    config.required_new_frames = static_cast<std::uint64_t>(std::max(0, frames));
    pnh_.param("settle_sec", config.required_settle_sec, 0.8);
    pnh_.param("max_frame_age_sec", config.max_frame_age_sec, 1.0);
    return config;
  }

  BlockDatasetStoreOptions LoadStoreOptions() {
    BlockDatasetStoreOptions options;
    double minimum = static_cast<double>(1ULL << 30);
    int recent = 20;
    pnh_.param("minimum_free_bytes", minimum, minimum);
    pnh_.param("recent_limit", recent, recent);
    options.minimum_free_bytes =
        static_cast<std::uintmax_t>(std::max(0.0, minimum));
    options.recent_limit = static_cast<std::size_t>(std::max(1, recent));
    return options;
  }

  void BuildCameraController() {
    set_auto_exposure_ = nh_.serviceClient<std_srvs::SetBool>(
        "/camera/set_color_auto_exposure");
    get_auto_exposure_ = nh_.serviceClient<orbbec_camera::GetBool>(
        "/camera/get_color_auto_exposure");
    set_exposure_ = nh_.serviceClient<orbbec_camera::SetInt32>(
        "/camera/set_color_exposure");
    get_exposure_ = nh_.serviceClient<orbbec_camera::GetInt32>(
        "/camera/get_color_exposure");
    set_gain_ = nh_.serviceClient<orbbec_camera::SetInt32>(
        "/camera/set_color_gain");
    get_gain_ = nh_.serviceClient<orbbec_camera::GetInt32>(
        "/camera/get_color_gain");
    set_auto_white_balance_ = nh_.serviceClient<orbbec_camera::SetInt32>(
        "/camera/set_auto_white_balance");
    get_auto_white_balance_ = nh_.serviceClient<orbbec_camera::GetInt32>(
        "/camera/get_auto_white_balance");
    set_white_balance_ = nh_.serviceClient<orbbec_camera::SetInt32>(
        "/camera/set_white_balance");
    get_white_balance_ = nh_.serviceClient<orbbec_camera::GetInt32>(
        "/camera/get_white_balance");

    CameraControlCalls calls;
    calls.set_auto_exposure = [this](bool value, std::string* error) {
      std_srvs::SetBool service; service.request.data = value;
      if (!set_auto_exposure_.call(service) || !service.response.success) {
        if (error) *error = service.response.message.empty() ? "set auto exposure failed" : service.response.message;
        return false;
      } return true;
    };
    auto set_int = [](ros::ServiceClient* client, int value, std::string* error) {
      orbbec_camera::SetInt32 service; service.request.data = value;
      if (!client->call(service) || !service.response.success) {
        if (error) *error = service.response.message.empty() ? "camera integer setting failed" : service.response.message;
        return false;
      } return true;
    };
    calls.set_exposure = [this, set_int](int v, std::string* e) { return set_int(&set_exposure_, v, e); };
    calls.set_gain = [this, set_int](int v, std::string* e) { return set_int(&set_gain_, v, e); };
    calls.set_auto_white_balance = [this, set_int](bool v, std::string* e) { return set_int(&set_auto_white_balance_, v ? 1 : 0, e); };
    calls.set_white_balance = [this, set_int](int v, std::string* e) { return set_int(&set_white_balance_, v, e); };
    calls.get_auto_exposure = [this](bool* value, std::string* error) {
      orbbec_camera::GetBool service;
      if (!get_auto_exposure_.call(service) || !service.response.success) {
        if (error) *error = service.response.message;
        return false;
      }
      *value = service.response.data;
      return true;
    };
    auto get_int = [](ros::ServiceClient* client, int* value, std::string* error) {
      orbbec_camera::GetInt32 service;
      if (!client->call(service) || !service.response.success) {
        if (error) *error = service.response.message;
        return false;
      }
      *value = service.response.data;
      return true;
    };
    calls.get_exposure = [this, get_int](int* v, std::string* e) { return get_int(&get_exposure_, v, e); };
    calls.get_gain = [this, get_int](int* v, std::string* e) { return get_int(&get_gain_, v, e); };
    calls.get_auto_white_balance = [this, get_int](bool* v, std::string* e) {
      int raw = 0; if (!get_int(&get_auto_white_balance_, &raw, e)) return false; *v = raw != 0; return true;
    };
    calls.get_white_balance = [this, get_int](int* v, std::string* e) { return get_int(&get_white_balance_, v, e); };
    calls.now_sec = [] { return ros::WallTime::now().toSec(); };
    camera_controller_ = std::make_unique<ColorCameraController>(std::move(calls));
  }

  void ImageCallback(const sensor_msgs::ImageConstPtr& message) {
    try {
      const cv::Mat image = cv_bridge::toCvShare(message, "bgr8")->image;
      const auto generation = frame_generation_.fetch_add(1) + 1;
      const double now = ros::WallTime::now().toSec();
      frame_buffer_.UpdateRaw(image, generation, now);
      last_frame_sec_.store(now);
    } catch (const cv_bridge::Exception& error) {
      ROS_WARN_THROTTLE(2.0, "dataset image conversion failed: %s", error.what());
    }
  }

  void CameraTimer(const ros::WallTimerEvent&) {
    std::lock_guard<std::mutex> lock(camera_mutex_);
    if (camera_snapshot_.verified || !camera_controller_) return;
    std::string error;
    if (camera_controller_->Apply(baseline_, &camera_snapshot_, &error)) {
      std::lock_guard<std::mutex> gate_lock(gate_mutex_);
      gate_.MarkParametersChanged(frame_generation_.load(),
                                  ros::WallTime::now().toSec());
      ROS_INFO("camera baseline applied and read back");
    } else {
      ROS_WARN_THROTTLE(5.0, "waiting for camera controls: %s", error.c_str());
    }
  }

  void VisionTimer(const ros::WallTimerEvent&) {
    std::string mode;
    { std::lock_guard<std::mutex> lock(preview_mutex_); mode = preview_mode_; }
    if (mode == "raw" || !pipeline_) return;
    bool expected = false;
    if (!vision_busy_.compare_exchange_strong(expected, true)) return;
    struct ResetVisionBusy {
      std::atomic<bool>* busy;
      ~ResetVisionBusy() { busy->store(false); }
    } reset{&vision_busy_};
    DatasetFrameSnapshot snapshot;
    if (!frame_buffer_.CloneRawForSave(&snapshot)) return;
    VisionResult result;
    std::string error;
    pipeline_->Process(snapshot.image, &result, &error);
    if (!result.annotated.empty())
      frame_buffer_.UpdateVision(result.annotated, snapshot.generation);
  }

  CaptureReadiness Readiness() {
    CameraSettingsSnapshot camera;
    { std::lock_guard<std::mutex> lock(camera_mutex_); camera = camera_snapshot_; }
    CaptureObservation observation{frame_generation_.load(), last_frame_sec_.load(),
                                   ros::WallTime::now().toSec(), camera.verified,
                                   store_.status().save_in_progress};
    std::lock_guard<std::mutex> lock(gate_mutex_);
    return gate_.Observe(observation);
  }

  http::HttpResponse JpegResponse(bool vision) {
    cv::Mat image;
    const bool available = vision ? frame_buffer_.CloneVisionPreview(&image)
                                  : frame_buffer_.CloneRawPreview(&image);
    if (!available) return JsonResponse(404, false, "图像尚未就绪", "{}", "image_unavailable");
    std::vector<unsigned char> encoded;
    if (!cv::imencode(".jpg", image, encoded, {cv::IMWRITE_JPEG_QUALITY, 88}))
      return JsonResponse(500, false, "JPEG 编码失败", "{}", "jpeg_failed");
    http::HttpResponse response;
    response.content_type = "image/jpeg";
    response.body.assign(reinterpret_cast<const char*>(encoded.data()), encoded.size());
    response.headers["Cache-Control"] = "no-store";
    return response;
  }

  http::HttpResponse StatusResponse() {
    const auto ready = Readiness();
    const auto store = store_.status();
    CameraSettingsSnapshot camera;
    { std::lock_guard<std::mutex> lock(camera_mutex_); camera = camera_snapshot_; }
    std::ostringstream data;
    data << "{\"ready\":" << (ready.ready ? "true" : "false")
         << ",\"readiness_code\":\"" << JsonEscape(ready.code)
         << "\",\"readiness_message\":\"" << JsonEscape(ready.message)
         << "\",\"new_frames\":" << ready.new_frames
         << ",\"settle_elapsed_sec\":" << ready.settle_elapsed_sec
         << ",\"frame_generation\":" << frame_generation_.load()
         << ",\"image_topic\":\"" << JsonEscape(image_topic_)
         << "\",\"output_root\":\"" << JsonEscape(store.root.string())
         << "\",\"saved_count\":" << store.valid_count
         << ",\"next_id\":" << store.next_id
         << ",\"free_bytes\":" << store.free_bytes
         << ",\"vision_available\":" << (pipeline_ ? "true" : "false")
         << ",\"camera\":{\"verified\":" << (camera.verified ? "true" : "false")
         << ",\"auto_exposure\":" << (camera.auto_exposure ? "true" : "false")
         << ",\"exposure\":" << camera.exposure << ",\"gain\":" << camera.gain
         << ",\"auto_white_balance\":" << (camera.auto_white_balance ? "true" : "false")
         << ",\"white_balance\":" << camera.white_balance << "}}";
    return JsonResponse(200, true, "ok", data.str());
  }

  http::HttpResponse Handle(const http::HttpRequest& request) {
    if (request.method == "GET" && (request.path == "/" || request.path == "/index.html" ||
                                     request.path == "/app.js" || request.path == "/styles.css")) {
      const std::string file = request.path == "/" ? "index.html" : request.path.substr(1);
      std::string body;
      if (!ReadFile(fs::path(web_root_) / file, &body))
        return JsonResponse(404, false, "页面文件不存在", "{}", "not_found");
      http::HttpResponse response; response.content_type = http::GuessMimeType(file); response.body = body; return response;
    }
    if (request.method == "GET" && request.path == "/api/status") return StatusResponse();
    if (request.method == "GET" && request.path == "/api/image/raw.jpg") return JpegResponse(false);
    if (request.method == "GET" && request.path == "/api/image/vision.jpg") return JpegResponse(true);
    if (request.method == "POST" && request.path == "/api/preview") {
      const auto it = request.form.find("mode");
      const std::string mode = it == request.form.end() ? "raw" : it->second;
      if (mode != "raw" && mode != "vision" && mode != "side_by_side")
        return JsonResponse(400, false, "无效预览模式", "{}", "invalid_preview_mode");
      { std::lock_guard<std::mutex> lock(preview_mutex_); preview_mode_ = mode; }
      return JsonResponse(200, true, "预览模式已切换", "{\"mode\":\"" + mode + "\"}");
    }
    if (request.method == "POST" && request.path == "/api/camera/apply") {
      CameraSettingsRequest desired;
      { std::lock_guard<std::mutex> lock(camera_mutex_); desired = camera_snapshot_; }
      desired.auto_exposure = FormBool(request.form, "auto_exposure", desired.auto_exposure);
      desired.exposure = FormInt(request.form, "exposure", desired.exposure);
      desired.gain = FormInt(request.form, "gain", desired.gain);
      desired.auto_white_balance = FormBool(request.form, "auto_white_balance", desired.auto_white_balance);
      desired.white_balance = FormInt(request.form, "white_balance", desired.white_balance);
      std::string error;
      { std::lock_guard<std::mutex> lock(camera_mutex_);
        if (!camera_controller_->Apply(desired, &camera_snapshot_, &error))
          return JsonResponse(500, false, error, "{}", "camera_apply_failed"); }
      { std::lock_guard<std::mutex> lock(gate_mutex_);
        gate_.MarkParametersChanged(frame_generation_.load(), ros::WallTime::now().toSec()); }
      return JsonResponse(200, true, "相机参数已应用并完成设备回读", "{}");
    }
    if (request.method == "POST" && request.path == "/api/store/root") {
      const auto it = request.form.find("root");
      if (it == request.form.end()) return JsonResponse(400, false, "目录不能为空", "{}", "missing_root");
      std::string error;
      std::lock_guard<std::mutex> lock(store_operation_mutex_);
      if (!store_.Open(it->second, &error)) return JsonResponse(400, false, error, "{}", error);
      output_root_ = it->second;
      return JsonResponse(200, true, "保存目录已切换并完成扫描", "{}");
    }
    if (request.method == "POST" && request.path == "/api/save") {
      const auto ready = Readiness();
      if (!ready.ready) return JsonResponse(409, false, ready.message, "{}", ready.code);
      DatasetFrameSnapshot snapshot;
      if (!frame_buffer_.CloneRawForSave(&snapshot)) return JsonResponse(409, false, "原图尚未就绪", "{}", "no_frame");
      CameraSettingsSnapshot camera;
      { std::lock_guard<std::mutex> lock(camera_mutex_); camera = camera_snapshot_; }
      DatasetSaveMetadata metadata;
      metadata.captured_at_iso8601 = LocalTimestamp(&metadata.captured_at_epoch_ms);
      metadata.timezone = timezone_;
      metadata.image_topic = image_topic_;
      metadata.exposure = camera.exposure; metadata.gain = camera.gain;
      metadata.auto_exposure = camera.auto_exposure;
      metadata.white_balance = camera.white_balance;
      metadata.auto_white_balance = camera.auto_white_balance;
      const auto note = request.form.find("note"); if (note != request.form.end()) metadata.note = note->second;
      DatasetSaveResult result; std::string error;
      std::lock_guard<std::mutex> lock(store_operation_mutex_);
      if (!store_.Save(snapshot.image, metadata, &result, &error))
        return JsonResponse(500, false, error, "{}", error);
      return JsonResponse(200, true, "已保存：" + result.image_path.filename().string(),
                          "{\"id\":" + std::to_string(result.record.id) +
                          ",\"basename\":\"" + JsonEscape(result.record.basename) + "\"}");
    }
    if (request.method == "GET" && request.path == "/api/recent") {
      const auto records = store_.Recent(); std::ostringstream data; data << "{\"items\":[";
      for (std::size_t i = 0; i < records.size(); ++i) {
        if (i) data << ',';
        data << "{\"id\":" << records[i].id << ",\"basename\":\""
          << JsonEscape(records[i].basename) << "\",\"captured_at\":\""
          << JsonEscape(records[i].captured_at_iso8601) << "\",\"note\":\""
          << JsonEscape(records[i].note) << "\"}";
      } data << "]}"; return JsonResponse(200, true, "ok", data.str());
    }
    if (request.method == "GET" && request.path == "/api/capture/image") {
      const auto it = request.query_params.find("id"); if (it == request.query_params.end()) return JsonResponse(400, false, "缺少 id", "{}");
      const auto records = store_.Recent();
      const auto found = std::find_if(records.begin(), records.end(), [&](const auto& r) { return std::to_string(r.id) == it->second; });
      if (found == records.end()) return JsonResponse(404, false, "图片不存在", "{}");
      std::string body; if (!ReadFile(store_.status().root / found->image_relative_path, &body)) return JsonResponse(404, false, "图片不存在", "{}");
      http::HttpResponse response; response.content_type = "image/png"; response.body = body; return response;
    }
    if (request.method == "POST" && request.path == "/api/trash") {
      const auto it = request.form.find("id"); if (it == request.form.end()) return JsonResponse(400, false, "缺少 id", "{}");
      std::uint64_t id = 0; try { id = std::stoull(it->second); } catch (...) { return JsonResponse(400, false, "id 无效", "{}"); }
      std::string error; std::lock_guard<std::mutex> lock(store_operation_mutex_);
      if (!store_.Trash(id, &error)) return JsonResponse(400, false, error, "{}", error);
      return JsonResponse(200, true, "已移入回收目录", "{}");
    }
    return JsonResponse(404, false, "接口不存在", "{}", "not_found");
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_sub_;
  ros::WallTimer camera_timer_;
  ros::WallTimer vision_timer_;
  http::SimpleHttpServer server_;
  DatasetCaptureGate gate_;
  DatasetFrameBuffer frame_buffer_;
  BlockDatasetStore store_;
  std::unique_ptr<ColorCameraController> camera_controller_;
  std::unique_ptr<VisionPipeline> pipeline_;
  AppConfig app_config_;
  CameraSettingsRequest baseline_;
  CameraSettingsSnapshot camera_snapshot_;
  std::atomic<std::uint64_t> frame_generation_{0};
  std::atomic<double> last_frame_sec_{0.0};
  std::atomic<bool> vision_busy_{false};
  std::mutex camera_mutex_, gate_mutex_, preview_mutex_, store_operation_mutex_;
  std::string preview_mode_ = "raw";
  std::string output_root_, web_root_, image_topic_, timezone_;
  int http_port_ = 8090;
  double vision_preview_fps_ = 3.0;
  ros::ServiceClient set_auto_exposure_, get_auto_exposure_, set_exposure_,
      get_exposure_, set_gain_, get_gain_, set_auto_white_balance_,
      get_auto_white_balance_, set_white_balance_, get_white_balance_;
};

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "block_dataset_capture_node");
  letbe::BlockDatasetCaptureNode node;
  if (!node.Init()) return 1;
  ros::AsyncSpinner spinner(3);
  spinner.start();
  ros::waitForShutdown();
  return 0;
}
