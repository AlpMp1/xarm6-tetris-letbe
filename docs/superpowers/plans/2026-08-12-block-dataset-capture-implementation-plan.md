# 方块顶面数据集采集工具实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 构建一套一条独立 ROS launch 命令即可启动的方块顶面数据采集工具，支持实时去畸变预览、真机相机参数调节、仅供观看的现有视觉效果以及可靠的干净 PNG 保存。

**Architecture:** 新的 C++ ROS 节点订阅 `/camera/color/image_rect_color`，通过 Orbbec 服务读写彩色相机参数，并在 `127.0.0.1:8090` 提供专属网页。纯 C++ 模块分别负责稳定帧门、相机设置状态机、单图元数据编解码和原子文件存储；`VisionPipeline` 只在用户打开识别预览时低频运行，其结果不进入图片或元数据。

**Tech Stack:** Ubuntu 20.04、ROS1 Noetic、C++17、OpenCV、image_transport、OrbbecSDK_ROS1 服务、现有 `SimpleHttpServer`、原生 HTML/CSS/JavaScript、GoogleTest、Node.js 逻辑测试。

## Global Constraints

- 采集工具与 `web/calibration_ui/`、`calibration_ui_node` 和正式任务启动完全独立。
- 不创建 xArm 客户端、机械臂状态订阅、吸盘或运动接口。
- 保存源只能是 `/camera/color/image_rect_color` 收到的 1280×720 去畸变 BGR 帧，不得从 JPEG 网页预览保存。
- 识别效果只存在于内存和浏览器预览，不写入 PNG、JSON 或 CSV，也不阻止保存。
- 不建立组、会话或目标图片数量；同一根目录持续单图递增追加。
- 默认根目录为 `~/letbe_datasets/block_top`，不能在代码中硬编码具体用户的 `/home/<name>`。
- 相机参数更新后至少等待 10 个新帧且不少于 0.8 秒；默认最大帧年龄为 1.0 秒。
- 默认最低剩余空间为 1 GiB；所有阈值通过 launch 参数覆盖。
- 保存成功提示只能在 PNG、JSON 和索引均完成后返回。
- 误拍文件移动到 `.trash/`，不永久删除，已有编号永不复用。
- 不引入新的 Web 框架、JSON 库或数据库。

## 文件结构

**新增纯逻辑与存储文件：**

- `src/letbe/include/letbe/dataset_capture_gate.h`：新鲜帧和参数稳定等待状态机。
- `src/letbe/src/dataset_capture_gate.cpp`：状态机实现。
- `src/letbe/include/letbe/dataset_frame_buffer.h`：线程安全地区分干净原图与识别预览。
- `src/letbe/src/dataset_frame_buffer.cpp`：原图、识别图更新与只读克隆实现。
- `src/letbe/include/letbe/color_camera_control.h`：相机请求、实际快照和可注入服务调用接口。
- `src/letbe/src/color_camera_control.cpp`：自动/手动曝光与白平衡切换顺序、回读逻辑。
- `src/letbe/include/letbe/dataset_capture_record.h`：单图元数据结构和编解码接口。
- `src/letbe/src/dataset_capture_record.cpp`：文件名、JSON、CSV 和像素校验值实现。
- `src/letbe/include/letbe/block_dataset_store.h`：持续追加数据集的公开存储接口。
- `src/letbe/src/block_dataset_store.cpp`：目录扫描、原子保存、索引重建、最近图片与回收实现。

**新增 ROS 与网页文件：**

- `src/letbe/src/block_dataset_capture_node.cpp`：ROS、相机服务、视觉线程、HTTP API 的薄编排层。
- `src/letbe/web/block_dataset_capture/index.html`：独立采集页面结构。
- `src/letbe/web/block_dataset_capture/app.js`：轮询、参数联动、保存反馈和图片浏览。
- `src/letbe/web/block_dataset_capture/styles.css`：独立响应式样式。
- `src/letbe/launch/block_dataset_capture.launch`：用户入口 launch。
- `src/letbe/launch/block_dataset_camera_stack.launch`：Gemini 335 与 `image_proc` 子栈。
- `src/letbe/scripts/block_dataset_camera_guard.sh`：启动子栈前只读检查 `/camera` 冲突。

**新增测试与文档：**

- `src/letbe/test/test_dataset_capture_gate.cpp`
- `src/letbe/test/test_dataset_frame_buffer.cpp`
- `src/letbe/test/test_color_camera_control.cpp`
- `src/letbe/test/test_dataset_capture_record.cpp`
- `src/letbe/test/test_block_dataset_store.cpp`
- `src/letbe/test/test_block_dataset_ui_logic.js`
- `src/letbe/test/test_block_dataset_capture_contract.cpp`
- `docs/12-dataset-capture.md`

**修改：**

- `src/letbe/CMakeLists.txt`：编译模块、节点、测试和安装脚本。
- `src/letbe/package.xml`：声明 `orbbec_camera` 与 `image_proc` 依赖。
- `README.md`、`src/letbe/README.md`、`docs/05-vision.md`、`docs/11-testing.md`：添加采集入口、完整命令和测试说明。

---

### Task 1: 参数稳定门与干净原图缓冲区

**Files:**
- Create: `src/letbe/include/letbe/dataset_capture_gate.h`
- Create: `src/letbe/src/dataset_capture_gate.cpp`
- Create: `src/letbe/test/test_dataset_capture_gate.cpp`
- Create: `src/letbe/include/letbe/dataset_frame_buffer.h`
- Create: `src/letbe/src/dataset_frame_buffer.cpp`
- Create: `src/letbe/test/test_dataset_frame_buffer.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: 单调递增的图像 `generation`、参数改变时间和当前墙钟时间。
- Produces: `DatasetCaptureGate::MarkParametersChanged()`、`Observe()`与结构化`CaptureReadiness`；`DatasetFrameBuffer::CloneRawForSave()`是保存端点取得图像的唯一接口，识别预览不能成为保存源。

- [ ] **Step 1: 写出失败测试，覆盖双条件稳定门和错误优先级**

```cpp
TEST(DatasetCaptureGateTest, RequiresBothTenNewFramesAndPointEightSeconds) {
  DatasetCaptureGate gate({10, 0.8, 1.0});
  gate.MarkParametersChanged(100, 5.0);
  EXPECT_EQ(gate.Observe({109, 5.79, 5.79, true, false}).code,
            "camera_settling");
  EXPECT_EQ(gate.Observe({110, 5.79, 5.79, true, false}).code,
            "camera_settling");
  EXPECT_TRUE(gate.Observe({110, 5.80, 5.80, true, false}).ready);
}

TEST(DatasetCaptureGateTest, RejectsMissingStaleInvalidAndBusyStates) {
  DatasetCaptureGate gate({10, 0.8, 1.0});
  EXPECT_EQ(gate.Observe({0, 0.0, 2.0, true, false}).code, "no_frame");
  EXPECT_EQ(gate.Observe({1, 1.0, 2.1, true, false}).code, "stale_frame");
  EXPECT_EQ(gate.Observe({1, 2.0, 2.0, false, false}).code,
            "camera_settings_unverified");
  EXPECT_EQ(gate.Observe({1, 2.0, 2.0, true, true}).code,
            "save_in_progress");
}
```

另写帧缓冲测试，用全 11 像素的原图和全 222 像素的识别图分别更新缓冲区，断言 `CloneRawForSave()`只返回全 11 的独立克隆；修改返回矩阵后不能影响缓冲区内部原图。

- [ ] **Step 2: 注册测试并确认它因接口不存在而失败**

Run: `catkin_make tests -j2`

Expected: 编译失败，提示 `dataset_capture_gate.h` 或相应类型不存在。

- [ ] **Step 3: 实现最小状态机**

```cpp
struct DatasetCaptureGateConfig {
  std::uint64_t required_new_frames = 10;
  double required_settle_sec = 0.8;
  double max_frame_age_sec = 1.0;
};

struct CaptureObservation {
  std::uint64_t frame_generation = 0;
  double frame_received_at_sec = 0.0;
  double now_sec = 0.0;
  bool camera_settings_verified = false;
  bool save_in_progress = false;
};

struct CaptureReadiness {
  bool ready = false;
  std::string code;
  std::string message;
  std::uint64_t new_frames = 0;
  double settle_elapsed_sec = 0.0;
};

class DatasetCaptureGate {
 public:
  explicit DatasetCaptureGate(DatasetCaptureGateConfig config);
  void MarkParametersChanged(std::uint64_t frame_generation, double now_sec);
  CaptureReadiness Observe(const CaptureObservation& observation) const;
};
```

检查顺序固定为：无帧、帧时间非法/过期、相机状态未回读、保存中、稳定帧不足、稳定时间不足、就绪。

实现帧缓冲接口：

```cpp
struct DatasetFrameSnapshot {
  cv::Mat image;
  std::uint64_t generation = 0;
  double received_at_sec = 0.0;
};

class DatasetFrameBuffer {
 public:
  void UpdateRaw(const cv::Mat& image, std::uint64_t generation,
                 double received_at_sec);
  void UpdateVision(const cv::Mat& annotated, std::uint64_t raw_generation);
  bool CloneRawForSave(DatasetFrameSnapshot* snapshot) const;
  bool CloneRawPreview(cv::Mat* image) const;
  bool CloneVisionPreview(cv::Mat* image) const;
};
```

三个克隆接口都在锁内复制，在锁外返回；保存接口没有“显示模式”参数。

- [ ] **Step 4: 运行该测试并确认通过**

Run:

```bash
catkin_make tests -j2
./devel/lib/letbe/test_dataset_capture_gate
./devel/lib/letbe/test_dataset_frame_buffer
```

Expected: 全部 `DatasetCaptureGateTest`与`DatasetFrameBufferTest`通过。

- [ ] **Step 5: 提交状态机**

```bash
git add src/letbe/include/letbe/dataset_capture_gate.h \
        src/letbe/src/dataset_capture_gate.cpp \
        src/letbe/test/test_dataset_capture_gate.cpp \
        src/letbe/include/letbe/dataset_frame_buffer.h \
        src/letbe/src/dataset_frame_buffer.cpp \
        src/letbe/test/test_dataset_frame_buffer.cpp \
        src/letbe/CMakeLists.txt
git commit -m "feat: add dataset capture readiness primitives"
```

---

### Task 2: 单图记录、文件名和无识别字段编解码

**Files:**
- Create: `src/letbe/include/letbe/dataset_capture_record.h`
- Create: `src/letbe/src/dataset_capture_record.cpp`
- Create: `src/letbe/test/test_dataset_capture_record.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: 相机实际快照、图像属性、人工备注和捕获时间。
- Produces: `DatasetCaptureRecord`、`BuildCaptureBasename()`、`SerializeCaptureRecordJson()`、`ParseCaptureRecordJson()`、`BuildManifestCsv()`、`Fnv1a64Pixels()`。

- [ ] **Step 1: 写失败测试，固定文件名、中文转义、往返解析和字段禁区**

```cpp
TEST(DatasetCaptureRecordTest, SerializesOnlySourceAndCameraMetadata) {
  DatasetCaptureRecord record;
  record.id = 12;
  record.basename = "blocktop_000012_20260812_210315";
  record.note = "偏暗，L块漏检";
  record.exposure = 25;
  record.gain = 15;
  record.auto_exposure = false;
  record.auto_white_balance = true;
  const std::string json = SerializeCaptureRecordJson(record);
  EXPECT_NE(json.find("偏暗，L块漏检"), std::string::npos);
  EXPECT_EQ(json.find("detected_count"), std::string::npos);
  EXPECT_EQ(json.find("vision"), std::string::npos);
  DatasetCaptureRecord parsed;
  ASSERT_TRUE(ParseCaptureRecordJson(json, &parsed, nullptr));
  EXPECT_EQ(parsed.id, 12U);
  EXPECT_EQ(parsed.note, record.note);
}
```

另加测试固定 `BuildCaptureBasename(12, "20260812_210315")` 返回 `blocktop_000012_20260812_210315`，并验证 CSV 对逗号、双引号和换行的转义。

- [ ] **Step 2: 注册测试并确认失败**

Run: `catkin_make tests -j2 && ./devel/lib/letbe/test_dataset_capture_record`

Expected: 编译失败，提示记录接口不存在。

- [ ] **Step 3: 定义完整记录结构与固定格式版本**

```cpp
struct DatasetCaptureRecord {
  int schema_version = 1;
  std::uint64_t id = 0;
  std::string basename;
  std::string image_relative_path;
  std::string captured_at_iso8601;
  std::int64_t captured_at_epoch_ms = 0;
  std::string timezone;
  int width = 0;
  int height = 0;
  std::string encoding = "bgr8";
  std::string image_topic;
  int exposure = 0;
  int gain = 0;
  bool auto_exposure = false;
  int white_balance = 0;
  bool auto_white_balance = true;
  std::string note;
  std::string pixel_checksum_fnv1a64;
};
```

实现一个仅解析本工具生成格式的严格 JSON 编解码器；缺少 `id`、`basename`、图片路径、尺寸或校验值时返回结构化错误，不引入第三方 JSON 依赖。

- [ ] **Step 4: 实现逐行像素 FNV-1a 64 位校验和 CSV 重建**

`Fnv1a64Pixels()`必须逐行处理 `cv::Mat::ptr(row)`，不能假定矩阵连续；哈希输入包含 `rows`、`cols`、`type()`及有效像素字节。

- [ ] **Step 5: 运行测试并确认通过**

Run: `catkin_make tests -j2 && ./devel/lib/letbe/test_dataset_capture_record`

Expected: 文件名、JSON 往返、CSV 转义和非连续矩阵哈希测试全部通过。

- [ ] **Step 6: 提交记录层**

```bash
git add src/letbe/include/letbe/dataset_capture_record.h \
        src/letbe/src/dataset_capture_record.cpp \
        src/letbe/test/test_dataset_capture_record.cpp \
        src/letbe/CMakeLists.txt
git commit -m "feat: define dataset capture records"
```

---

### Task 3: 持续追加、原子保存与可恢复回收

**Files:**
- Create: `src/letbe/include/letbe/block_dataset_store.h`
- Create: `src/letbe/src/block_dataset_store.cpp`
- Create: `src/letbe/test/test_block_dataset_store.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: Task 2 的 `DatasetCaptureRecord` 与干净 `cv::Mat`。
- Produces: `BlockDatasetStore::Open()`、`Save()`、`Trash()`、`Recent()`、`status()`；后端不直接拼目录或写 CSV。

- [ ] **Step 1: 写失败测试，使用唯一 `/tmp` 目录覆盖保存、续号和回收**

```cpp
TEST(BlockDatasetStoreTest, SavesLosslessPairAndContinuesAfterReopen) {
  const fs::path root = UniqueTestDirectory();
  BlockDatasetStore first({1024, 20});
  ASSERT_TRUE(first.Open(root.string(), nullptr));
  cv::Mat image(720, 1280, CV_8UC3, cv::Scalar(10, 20, 30));
  DatasetSaveResult one;
  ASSERT_TRUE(first.Save(image, ExampleMetadata(), &one, nullptr));
  EXPECT_EQ(one.record.id, 1U);
  EXPECT_EQ(cv::imread(one.image_path.string()).size(), image.size());

  BlockDatasetStore reopened({1024, 20});
  ASSERT_TRUE(reopened.Open(root.string(), nullptr));
  DatasetSaveResult two;
  ASSERT_TRUE(reopened.Save(image, ExampleMetadata(), &two, nullptr));
  EXPECT_EQ(two.record.id, 2U);
}
```

再覆盖：JSON 缺失不计为有效图、索引可从 JSON 重建、不可写根目录失败、低磁盘阈值失败、`Trash(1)`移动成对文件、编号 1 不复用、并发第二次保存返回 `save_in_progress`。

- [ ] **Step 2: 注册测试并确认失败**

Run: `catkin_make tests -j2 && ./devel/lib/letbe/test_block_dataset_store`

Expected: 编译失败，提示存储接口不存在。

- [ ] **Step 3: 实现公开存储接口**

```cpp
struct BlockDatasetStoreOptions {
  std::uintmax_t minimum_free_bytes = 1ULL << 30;
  std::size_t recent_limit = 20;
};

struct DatasetSaveMetadata {
  std::string captured_at_iso8601;
  std::int64_t captured_at_epoch_ms = 0;
  std::string timezone;
  std::string image_topic;
  int exposure = 0;
  int gain = 0;
  bool auto_exposure = false;
  int white_balance = 0;
  bool auto_white_balance = true;
  std::string note;
};

class BlockDatasetStore {
 public:
  explicit BlockDatasetStore(BlockDatasetStoreOptions options);
  bool Open(const std::string& requested_root, std::string* error);
  bool Save(const cv::Mat& clean_rectified_bgr,
            const DatasetSaveMetadata& metadata,
            DatasetSaveResult* result, std::string* error);
  bool Trash(std::uint64_t id, std::string* error);
  std::vector<DatasetCaptureRecord> Recent() const;
  DatasetStoreStatus status() const;
};
```

`~`只接受单独的 `~` 或 `~/...`，通过 `getpwuid(getuid())`解析，不读取或覆盖通用 shell 变量。根路径解析后必须为绝对路径。

- [ ] **Step 4: 实现原子保存与失败恢复**

在同一目标目录写 `.tmp.<pid>.<id>.png` 和 `.tmp.<pid>.<id>.json`，重新读取 PNG 并比较尺寸、类型及像素校验值后再改名。索引通过 `manifest.csv.tmp`整体重写后原子替换；若最终索引失败，把本次成对文件移动到 `.recovery/`并返回失败，避免网页重试时产生两个有效样本。

- [ ] **Step 5: 实现启动扫描、诊断和 `.trash/`**

以 `metadata/*.json`为事实来源，只有 JSON 可解析、对应 PNG 存在且校验一致时计入有效图。扫描 `images/`中的孤立 PNG 和损坏 JSON 并放入 `DatasetStoreStatus::diagnostics`，不覆盖它们。回收时将 PNG 和 JSON分别移动到 `.trash/images/`与`.trash/metadata/`，总索引行的 `state`写为 `trashed`。

- [ ] **Step 6: 运行存储测试并确认通过**

Run: `catkin_make tests -j2 && ./devel/lib/letbe/test_block_dataset_store`

Expected: 原子写入、重启续号、诊断、低空间、并发和回收测试全部通过。

- [ ] **Step 7: 提交存储层**

```bash
git add src/letbe/include/letbe/block_dataset_store.h \
        src/letbe/src/block_dataset_store.cpp \
        src/letbe/test/test_block_dataset_store.cpp \
        src/letbe/CMakeLists.txt
git commit -m "feat: add append-only block dataset store"
```

---

### Task 4: 可测试的彩色相机参数控制器

**Files:**
- Create: `src/letbe/include/letbe/color_camera_control.h`
- Create: `src/letbe/src/color_camera_control.cpp`
- Create: `src/letbe/test/test_color_camera_control.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: 由 ROS 节点包装的 set/get 回调。
- Produces: `ColorCameraController::Apply()`和`Refresh()`，保证设置顺序与设备实际值回读一致。

- [ ] **Step 1: 写失败测试，固定服务调用顺序**

```cpp
TEST(ColorCameraControllerTest, DisablesAutomaticModesBeforeManualValues) {
  std::vector<std::string> calls;
  CameraControlCalls fake = RecordingCalls(&calls);
  ColorCameraController controller(fake);
  CameraSettingsRequest request{false, 30, 12, false, 4500};
  CameraSettingsSnapshot actual;
  ASSERT_TRUE(controller.Apply(request, &actual, nullptr));
  EXPECT_EQ(calls, (std::vector<std::string>{
      "set_auto_exposure:false", "set_exposure:30", "set_gain:12",
      "set_auto_white_balance:false", "set_white_balance:4500",
      "get_auto_exposure", "get_exposure", "get_gain",
      "get_auto_white_balance", "get_white_balance"}));
}
```

增加自动模式测试，确认开启自动曝光时不写手动曝光/增益，开启自动白平衡时不写手动白平衡；任意 set/get 失败时 `verified=false`并保留错误信息。

- [ ] **Step 2: 注册测试并确认失败**

Run: `catkin_make tests -j2 && ./devel/lib/letbe/test_color_camera_control`

Expected: 编译失败，提示相机控制接口不存在。

- [ ] **Step 3: 实现无 ROS 依赖的控制器接口**

```cpp
struct CameraSettingsRequest {
  bool auto_exposure = false;
  int exposure = 25;
  int gain = 15;
  bool auto_white_balance = true;
  int white_balance = 0;
};

struct CameraSettingsSnapshot : CameraSettingsRequest {
  bool verified = false;
  double verified_at_sec = 0.0;
};

struct CameraControlCalls {
  std::function<bool(bool, std::string*)> set_auto_exposure;
  std::function<bool(int, std::string*)> set_exposure;
  std::function<bool(int, std::string*)> set_gain;
  std::function<bool(bool, std::string*)> set_auto_white_balance;
  std::function<bool(int, std::string*)> set_white_balance;
  std::function<bool(bool*, std::string*)> get_auto_exposure;
  std::function<bool(int*, std::string*)> get_exposure;
  std::function<bool(int*, std::string*)> get_gain;
  std::function<bool(bool*, std::string*)> get_auto_white_balance;
  std::function<bool(int*, std::string*)> get_white_balance;
  std::function<double()> now_sec;
};
```

- [ ] **Step 4: 运行测试并确认通过**

Run: `catkin_make tests -j2 && ./devel/lib/letbe/test_color_camera_control`

Expected: 顺序、回读和失败传播测试全部通过。

- [ ] **Step 5: 提交相机控制器**

```bash
git add src/letbe/include/letbe/color_camera_control.h \
        src/letbe/src/color_camera_control.cpp \
        src/letbe/test/test_color_camera_control.cpp \
        src/letbe/CMakeLists.txt
git commit -m "feat: add verified color camera controls"
```

---

### Task 5: 独立采集后端、原图预览和相机 API

**Files:**
- Create: `src/letbe/src/block_dataset_capture_node.cpp`
- Modify: `src/letbe/CMakeLists.txt`
- Modify: `src/letbe/package.xml`

**Interfaces:**
- Consumes: Tasks 1、3、4，ROS去畸变图和 Orbbec 服务。
- Produces: 独立 HTTP 服务、实时原图端点、状态端点和相机应用端点。

- [ ] **Step 1: 先把构建契约写入 CMake 和 package.xml，并确认缺少节点时失败**

在 `find_package(catkin REQUIRED COMPONENTS ...)`、`catkin_package(CATKIN_DEPENDS ...)`和`package.xml`中加入 `orbbec_camera`；`image_proc`作为运行依赖。新增：

```cmake
add_executable(block_dataset_capture_node
  src/block_dataset_capture_node.cpp
  src/simple_http_server.cpp
)
target_link_libraries(block_dataset_capture_node
  letbe_core ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
```

Run: `catkin_make -j2`

Expected: 失败，提示 `block_dataset_capture_node.cpp`不存在。

- [ ] **Step 2: 实现节点初始化与严格依赖边界**

节点加载 `app.yaml`、创建图像订阅、Orbbec服务客户端、`BlockDatasetStore`、`DatasetCaptureGate`和 `SimpleHttpServer`。源文件只能包含 `orbbec_camera/*`、`std_srvs/*`与图像相关 ROS 头，不得包含 `xarm_msgs`。

初始化参数：

```text
~http_port=8090
~web_root=$(find letbe)/web/block_dataset_capture
~output_root=~/letbe_datasets/block_top
~max_frame_age_sec=1.0
~settle_frames=10
~settle_sec=0.8
~minimum_free_bytes=1073741824
~vision_preview_fps=3.0
```

- [ ] **Step 3: 包装真实 Orbbec 服务并在启动时应用正式基线**

创建以下服务客户端：

```text
/camera/set_color_auto_exposure   std_srvs/SetBool
/camera/get_color_auto_exposure   orbbec_camera/GetBool
/camera/set_color_exposure        orbbec_camera/SetInt32
/camera/get_color_exposure        orbbec_camera/GetInt32
/camera/set_color_gain            orbbec_camera/SetInt32
/camera/get_color_gain            orbbec_camera/GetInt32
/camera/set_auto_white_balance    orbbec_camera/SetInt32
/camera/get_auto_white_balance    orbbec_camera/GetInt32
/camera/set_white_balance         orbbec_camera/SetInt32
/camera/get_white_balance         orbbec_camera/GetInt32
```

等服务就绪后应用 `{auto_exposure=false, exposure=app.yaml值, gain=app.yaml值, auto_white_balance=true}`并回读；随后调用 `MarkParametersChanged()`。

- [ ] **Step 4: 实现原图缓存和基础 HTTP 端点**

必须提供：

```text
GET  /                         静态 index.html
GET  /app.js                   静态 JavaScript
GET  /styles.css               静态 CSS
GET  /api/status               相机、帧、稳定门、目录和实际参数
GET  /api/image/raw.jpg        最新干净帧的 JPEG 预览
POST /api/camera/apply         应用完整 CameraSettingsRequest
POST /api/store/root           切换并扫描保存根目录
```

图像回调只调用 `DatasetFrameBuffer::UpdateRaw()`、递增 generation 并记录 `ros::WallTime`；JPEG 编码使用 `CloneRawPreview()`取得的克隆，避免阻塞 30 FPS 回调。

- [ ] **Step 5: 构建并手工调用无相机状态端点**

Run:

```bash
catkin_make -j2
source devel/setup.bash
roscore
```

在另一个终端运行：

```bash
source /home/lhy/xarm_ws/devel/setup.bash
rosrun letbe block_dataset_capture_node _http_port:=8090
curl -s http://127.0.0.1:8090/api/status
```

Expected: JSON明确返回相机服务未就绪、无图像、保存未就绪；进程不尝试机械臂连接。

- [ ] **Step 6: 提交基础后端**

```bash
git add src/letbe/src/block_dataset_capture_node.cpp \
        src/letbe/CMakeLists.txt src/letbe/package.xml
git commit -m "feat: add standalone dataset capture backend"
```

---

### Task 6: 保存、最近图片、回收和只读视觉预览 API

**Files:**
- Modify: `src/letbe/src/block_dataset_capture_node.cpp`
- Create: `src/letbe/test/test_block_dataset_capture_contract.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: Task 5 节点、Task 3 存储和正式 `VisionPipeline`。
- Produces: 完整采集 API 与按需视觉工作线程。

- [ ] **Step 1: 写失败契约测试，锁定端点和禁用字段**

```cpp
TEST(BlockDatasetCaptureContract, KeepsVisionPreviewOutOfPersistence) {
  const std::string source = ReadFile(LETBE_CAPTURE_NODE_PATH);
  EXPECT_NE(source.find("/api/capture/save"), std::string::npos);
  EXPECT_NE(source.find("/api/image/vision.jpg"), std::string::npos);
  EXPECT_NE(source.find("VisionPipeline"), std::string::npos);
  EXPECT_NE(source.find("CloneRawForSave"), std::string::npos);
  EXPECT_EQ(source.find("xarm_msgs"), std::string::npos);
  const std::string record = ReadFile(LETBE_CAPTURE_RECORD_PATH);
  EXPECT_EQ(record.find("detected_count"), std::string::npos);
  EXPECT_EQ(record.find("vision_result"), std::string::npos);
}
```

Run: `catkin_make tests -j2 && ./devel/lib/letbe/test_block_dataset_capture_contract`

Expected: 测试因缺少端点或测试目标而失败。

- [ ] **Step 2: 实现保存和图库端点**

新增：

```text
POST /api/capture/save          锁定最新原图和已验证相机快照后保存
GET  /api/capture/recent        返回最近有效记录，不返回识别结果
GET  /api/capture/image?id=N    返回指定已保存 PNG
POST /api/capture/trash         将指定编号移动到 .trash
```

保存入口先把 `save_in_progress=true`写入状态，再调用 `DatasetCaptureGate::Observe()`；成功响应必须包含 `id`、完整路径、相对路径和有效图片总数。所有返回路径经过 JSON 转义。

- [ ] **Step 3: 实现按需视觉线程和显示模式**

新增：

```text
POST /api/preview/mode          mode=raw|vision|side_by_side
GET  /api/image/vision.jpg      最新内存 annotated 预览
```

工作线程仅在 `vision`或`side_by_side`模式运行，每次从最新原图克隆，按 `vision_preview_fps`限速并调用正式 `VisionPipeline::Process()`。即使 pipeline 返回 gate failure，只要 `result.annotated`非空就更新预览；错误只进入当前状态和日志，不传给存储对象。

- [ ] **Step 4: 固定保存端点只能通过原图缓冲接口取帧**

保存端点必须调用 `frame_buffer_.CloneRawForSave(&snapshot)`，然后把 `snapshot.image`传给 `store_.Save()`；视觉线程只能调用 `UpdateVision()`。Task 1 的可执行缓冲测试验证即使识别图完全不同，保存克隆仍逐字节等于原图；本任务契约测试验证节点源代码确实使用这个唯一接口。

- [ ] **Step 5: 运行相关测试与构建**

Run:

```bash
catkin_make -j2
catkin_make run_tests_letbe_gtest_test_block_dataset_capture_contract -j2
catkin_test_results build/test_results/letbe
```

Expected: 新契约测试通过，0 errors、0 failures。

- [ ] **Step 6: 提交完整后端 API**

```bash
git add src/letbe/src/block_dataset_capture_node.cpp \
        src/letbe/test/test_block_dataset_capture_contract.cpp \
        src/letbe/CMakeLists.txt
git commit -m "feat: add dataset capture and preview APIs"
```

---

### Task 7: 独立浏览器采集页面

**Files:**
- Create: `src/letbe/web/block_dataset_capture/index.html`
- Create: `src/letbe/web/block_dataset_capture/app.js`
- Create: `src/letbe/web/block_dataset_capture/styles.css`
- Create: `src/letbe/test/test_block_dataset_ui_logic.js`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: Tasks 5～6 的 HTTP API。
- Produces: 可实时调参、切换预览、保存并明确提示结果的独立页面。

- [ ] **Step 1: 先写 Node.js 失败测试固定相机联动和保存按钮状态**

```js
assert.deepEqual(cameraFieldState({
  auto_exposure: true, auto_white_balance: false,
}), {
  exposureDisabled: true,
  gainDisabled: true,
  whiteBalanceDisabled: false,
});

assert.equal(captureButtonState({ ready: false, code: "camera_settling" }).label,
             "相机参数稳定中…");
assert.equal(captureButtonState({ ready: true }).disabled, false);
assert.equal(saveSuccessText({ id: 7, path: "/data/images/a.png" }),
             "保存成功：/data/images/a.png");
```

Run: `node src/letbe/test/test_block_dataset_ui_logic.js`

Expected: 失败，提示导出函数或 `app.js`不存在。

- [ ] **Step 2: 实现页面结构**

页面只包含：状态栏、预览模式切换、实时图区域、相机参数卡、保存目录与备注、醒目的保存按钮、操作提示和最近图片。HTML中不得出现“机械臂”“xArm”“必选任务”“进阶任务”或运动按钮。

- [ ] **Step 3: 实现参数实时调节与实际值回显**

数字输入和加减步进按钮的 `input`事件使用 300 ms debounce；`change`或 Enter 时立即提交。请求进行中保留最后一次用户值，并在前一请求结束后只补交最新值。每次成功响应用 `actual`字段刷新控件；失败时恢复服务回读值并显示红色提示。设备范围由 Orbbec 服务校验，页面不伪造固定上下限。

- [ ] **Step 4: 实现预览与保存交互**

原图刷新频率设为 5 FPS；识别图刷新频率设为 3 FPS。模式切换先 POST `/api/preview/mode`，再显示对应一个或两个 `<img>`。保存时立即禁用按钮，成功后：

```js
showToast(`保存成功：${data.path}`, "success");
saveButton.textContent = "已保存 ✓";
```

随后刷新计数和最近缩略图；失败只显示错误，不本地增加计数。回收按钮必须调用 `window.confirm()`。

- [ ] **Step 5: 暴露纯函数并运行 Node.js 测试**

浏览器代码末尾仅在 Node 环境导出：

```js
if (typeof module !== "undefined") {
  module.exports = {
    cameraFieldState,
    captureButtonState,
    saveSuccessText,
    normalizePreviewMode,
  };
}
```

Run: `node src/letbe/test/test_block_dataset_ui_logic.js`

Expected: 输出 `block dataset UI logic tests passed`。

- [ ] **Step 6: 构建并提交独立页面**

Run: `catkin_make tests -j2`

```bash
git add src/letbe/web/block_dataset_capture \
        src/letbe/test/test_block_dataset_ui_logic.js \
        src/letbe/CMakeLists.txt
git commit -m "feat: add standalone dataset capture page"
```

---

### Task 8: 安全的一键相机栈与独立 launch

**Files:**
- Create: `src/letbe/launch/block_dataset_camera_stack.launch`
- Create: `src/letbe/launch/block_dataset_capture.launch`
- Create: `src/letbe/scripts/block_dataset_camera_guard.sh`
- Modify: `src/letbe/test/test_block_dataset_capture_contract.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: Gemini 330 系列官方 launch、`image_proc`、Task 5 节点。
- Produces: `roslaunch letbe block_dataset_capture.launch`完整独立入口，并在启动设备前检查冲突。

- [ ] **Step 1: 扩展失败契约测试固定 launch 内容**

测试要求：

- 用户入口 launch 不引用 `calibration_ui.launch`、`full_system.launch`或任何 xArm launch。
- 默认端口为 8090，默认输出根为 `~/letbe_datasets/block_top`。
- 相机子栈固定 1280×720@30、关闭自动曝光、初始曝光25、增益15、自动白平衡开启、50 Hz电源频率。
- `image_proc`位于 `/camera/color`命名空间。
- guard 发现 `/camera/set_color_exposure`或 `/camera/color/image_raw`时非零退出，并且检查发生在嵌套相机 launch 之前。

Run: `catkin_make tests -j2 && ./devel/lib/letbe/test_block_dataset_capture_contract`

Expected: launch和guard尚不存在，测试失败。

- [ ] **Step 2: 实现相机子栈 launch**

```xml
<include file="$(find orbbec_camera)/launch/gemini_330_series.launch">
  <arg name="camera_name" value="camera"/>
  <arg name="color_width" value="1280"/>
  <arg name="color_height" value="720"/>
  <arg name="color_fps" value="30"/>
  <arg name="enable_depth" value="false"/>
  <arg name="enable_color_auto_exposure" value="false"/>
  <arg name="color_exposure" value="25"/>
  <arg name="color_gain" value="15"/>
  <arg name="enable_color_auto_white_balance" value="true"/>
  <arg name="color_powerline_freq" value="50hz"/>
</include>
<node pkg="image_proc" type="image_proc" name="image_proc" ns="/camera/color"/>
```

- [ ] **Step 3: 实现只读冲突 guard 和入口 launch**

guard 用 `rosservice list`和`rostopic list`检查确切名称；存在冲突时输出“请先关闭现有相机/正式前端”，并在启动任何新驱动前退出。无冲突时使用 `exec roslaunch letbe block_dataset_camera_stack.launch`，让外层 roslaunch 终止时信号能传到嵌套栈。

入口 launch 把 guard 设为 `required="true"`，同时启动 `block_dataset_capture_node`。节点允许等待相机服务和图像，不因启动顺序短暂缺失而退出。

- [ ] **Step 4: 注册安装和运行契约测试**

在 CMake 中加入：

```cmake
install(PROGRAMS scripts/block_dataset_camera_guard.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
```

保持脚本可执行位。

Run:

```bash
chmod +x src/letbe/scripts/block_dataset_camera_guard.sh
catkin_make -j2
./devel/lib/letbe/test_block_dataset_capture_contract
```

Expected: 构建与契约测试通过。

- [ ] **Step 5: 提交独立启动栈**

```bash
git add src/letbe/launch/block_dataset_capture.launch \
        src/letbe/launch/block_dataset_camera_stack.launch \
        src/letbe/scripts/block_dataset_camera_guard.sh \
        src/letbe/test/test_block_dataset_capture_contract.cpp \
        src/letbe/CMakeLists.txt
git commit -m "feat: add guarded dataset capture launch"
```

---

### Task 9: 用户文档、全量验证与真机检查表

**Files:**
- Create: `docs/12-dataset-capture.md`
- Modify: `README.md`
- Modify: `src/letbe/README.md`
- Modify: `docs/05-vision.md`
- Modify: `docs/11-testing.md`

**Interfaces:**
- Consumes: 已完成的 launch、网页和 API。
- Produces: 可复制的完整命令、采集说明、目录说明、退出方法和实机验收记录模板。

- [ ] **Step 1: 编写独立使用文档**

文档开头必须直接给出完整分行命令：

```bash
cd /home/lhy/xarm_ws

source /opt/ros/noetic/setup.bash
source /home/lhy/xarm_ws/devel/setup.bash

roslaunch letbe block_dataset_capture.launch
```

随后明确浏览器打开 `http://127.0.0.1:8090`，Ctrl+C退出；说明默认路径、切换根目录、参数稳定提示、三种预览、保存成功提示、`.trash/`恢复方式，以及“识别图只看不存”。

- [ ] **Step 2: 添加数据采集建议但不设置页面目标**

说明用户可以自行收集约30种不同布局，每个布局保存任意数量的真实光照与相机条件；页面不记录组，也不强制目标数。提醒保存算法漏检、误检和顶面不准的困难画面，并说明训练划分阶段需要再做近重复聚类，不能直接随机拆相似图片。

- [ ] **Step 3: 运行格式、构建和全量测试**

Run:

```bash
git diff --check
catkin_make -DCATKIN_ENABLE_TESTING=ON -j2
catkin_make run_tests -j2
catkin_test_results build/test_results
```

Expected: 构建退出码0；测试汇总为0 errors、0 failures。

- [ ] **Step 4: 离线启动验证**

在不接相机时运行入口 launch，确认页面服务可启动并报告相机等待状态；若 guard 因已有相机而退出，先关闭现有相机再测。检查：

```bash
curl -s http://127.0.0.1:8090/api/status
rg -n "xarm|move_line|vacuum" src/letbe/src/block_dataset_capture_node.cpp \
  src/letbe/web/block_dataset_capture src/letbe/launch/block_dataset_capture.launch
```

Expected: 状态JSON合法；第二条命令无匹配。

- [ ] **Step 5: 按规格执行真机验收并记录事实**

依次验证：动态曝光/增益、自动曝光、自动白平衡、手动白平衡、稳定等待、原图/识别/并排模式、识别失败仍保存、保存PNG始终为干净原图、绿色成功路径、重启续号、切换根目录、断相机拒绝保存和 `.trash/`回收。记录每项通过/失败与实际相机服务返回值，不把未执行项目写成“已通过”。

- [ ] **Step 6: 提交文档与验收基线**

```bash
git add README.md src/letbe/README.md docs/05-vision.md \
        docs/11-testing.md docs/12-dataset-capture.md
git commit -m "docs: explain block dataset capture workflow"
```

- [ ] **Step 7: 最终检查提交范围**

Run:

```bash
git status --short --branch
git log --oneline --decorate -12
git diff HEAD~9..HEAD --stat
```

Expected: 工作树干净；提交仅涉及本计划列出的采集工具、依赖、测试和文档，不包含模型训练或正式视觉替换。
