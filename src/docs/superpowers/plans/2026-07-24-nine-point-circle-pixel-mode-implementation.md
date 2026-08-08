# 九点取料标定双像素模式 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在现有标定前端中提供正方形顶面与三孔中间圆两种像素获取方式，并让圆孔模式按 15 帧融合结果逐点完成九点取料标定。

**Architecture:** 现有圆孔算法保持不变，新增一个无 ROS 的桥接单元，把 15 张图转换为一个带标签、代表帧、效果图和 Mask 的取料点。`calibration_ui_node` 只负责按请求采集 15 个后续帧、持久化最终结果和复用现有会话写点；前端只负责模式选择、控件切换和成功后的编号推进。

**Tech Stack:** C++17、OpenCV、ROS1 Noetic、GoogleTest、原生 HTML/CSS/JavaScript。

## Global Constraints

- 正方形模式的现有多点、HSV、排序、编号和写入行为不得改变。
- 圆孔模式每次只写一个中孔亚像素点，固定处理 15 帧且至少 12 帧有效。
- 15 张过程帧只驻留内存，成功或失败后立即释放，不逐帧写盘。
- 圆孔成功才推进标签和轮次；失败不写 CSV、不推进、不回退到其他中心。
- 视觉采集不调用 xArm 服务、不移动机械臂、不自动覆盖 `pick_transform`。
- 不增加配置项、调参面板、前端框架、npm 或第三方依赖。
- 当前 `/home/lhy/xarm_ws/.git` 和 `/home/lhy/xarm_ws/src/.git` 为空，无法创建 worktree 或提交；每项使用测试输出和文件 diff 作为检查点。

---

### Task 1: 15 帧到单个标定点的无 ROS 桥接单元

**Files:**
- Create: `src/letbe/include/letbe/circle_pick_extractor.h`
- Create: `src/letbe/src/circle_pick_extractor.cpp`
- Create: `src/letbe/test/test_circle_pick_extractor.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: `DetectCircleCenter`、`FuseCircleCenters`、`DrawCircleCenterResult`。
- Produces:

```cpp
struct CirclePickExtractionResult {
  bool ok = false;
  std::string status;
  std::string label;
  std::string next_label;
  cv::Point2d center;
  std::size_t representative_index = 0;
  int valid_frames = 0;
  double center_mad_px = 0.0;
  double center_max_error_px = 0.0;
  double midpoint_error_px = 0.0;
  cv::Mat representative_frame;
  cv::Mat debug_image;
  cv::Mat mask;
};

std::optional<std::string> NextCalibrationLabel(const std::string& label);

CirclePickExtractionResult ExtractCirclePickPoint(
    const std::vector<cv::Mat>& frames,
    const std::string& label,
    const CircleMvpOptions& options = CircleMvpOptions{});
```

- [ ] **Step 1: 写失败测试，锁定单点、标签与失败关闭**

在 `test_circle_pick_extractor.cpp` 用合成三孔帧覆盖：

```cpp
TEST(CirclePickExtractorTest, ReturnsOneFusedMiddlePointAndNextLabel) {
  std::vector<cv::Mat> frames(15, MakeThreeHoleImage());
  const CirclePickExtractionResult result =
      ExtractCirclePickPoint(frames, "p01");
  ASSERT_TRUE(result.ok) << result.status;
  EXPECT_EQ(result.label, "p01");
  EXPECT_EQ(result.next_label, "p02");
  EXPECT_NEAR(result.center.x, 320.0, 0.5);
  EXPECT_NEAR(result.center.y, 180.0, 0.5);
  EXPECT_EQ(result.valid_frames, 15);
  EXPECT_FALSE(result.debug_image.empty());
  EXPECT_FALSE(result.mask.empty());
}

TEST(CirclePickExtractorTest, PreservesLabelWidthAcrossCarry) {
  EXPECT_EQ(NextCalibrationLabel("p09"), std::optional<std::string>("p10"));
  EXPECT_EQ(NextCalibrationLabel("c009"), std::optional<std::string>("c010"));
  EXPECT_FALSE(NextCalibrationLabel("p").has_value());
}

TEST(CirclePickExtractorTest, RejectsWrongFrameCountWithoutPoint) {
  std::vector<cv::Mat> frames(14, MakeThreeHoleImage());
  const CirclePickExtractionResult result =
      ExtractCirclePickPoint(frames, "p01");
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, "WRONG_FRAME_COUNT");
  EXPECT_TRUE(result.debug_image.empty());
}
```

- [ ] **Step 2: 构建并确认测试因接口缺失而失败**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make test_circle_pick_extractor
```

Expected: 编译失败，提示 `circle_pick_extractor.h` 或接口不存在。

- [ ] **Step 3: 实现最小桥接单元**

`NextCalibrationLabel` 解析末尾正整数，保持原数字最小宽度。`ExtractCirclePickPoint` 必须：

```cpp
if (frames.size() != static_cast<std::size_t>(options.frame_count)) {
  result.status = "WRONG_FRAME_COUNT";
  return result;
}
const auto next = NextCalibrationLabel(label);
if (!next.has_value()) {
  result.status = "INVALID_LABEL";
  return result;
}
for (const cv::Mat& frame : frames) {
  detections.push_back(DetectCircleCenter(frame, options));
}
const CircleBatchResult batch = FuseCircleCenters(detections, options);
if (!batch.ok) {
  result.status = batch.status;
  return result;
}
```

成功时从 `batch.representative_index` 取得代表帧和单帧结果，保存浮点中心、质量值、效果图及三孔 Mask；不得取整中心。

- [ ] **Step 4: 接入 CMake 并验证定向测试**

把 `src/circle_pick_extractor.cpp` 加入 `letbe_calibration`，添加并链接 `test_circle_pick_extractor`。

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make test_circle_pick_extractor
devel/lib/letbe/test_circle_pick_extractor --gtest_color=no
```

Expected: 所有桥接测试通过。

---

### Task 2: 标定后端按需采集圆孔 15 帧

**Files:**
- Modify: `src/letbe/src/calibration_ui_node.cpp`
- Test: `src/letbe/test/test_circle_pick_extractor.cpp`

**Interfaces:**
- Consumes: `ExtractCirclePickPoint(frames, label)`。
- Produces: `/api/pick/capture` 的 `pixel_method=circle_middle` 分支，以及成功响应字段：

```json
{
  "pixel_method": "circle_middle",
  "count": 1,
  "review_count": 0,
  "label": "p01",
  "next_label": "p02",
  "center": [578.451, 273.670],
  "valid_frames": 15,
  "center_mad_px": 0.047,
  "center_max_error_px": 0.126,
  "midpoint_error_px": 0.063,
  "frame": ".../round_01.png",
  "debug": ".../round_01_debug.png",
  "mask": ".../round_01_mask.png"
}
```

- [ ] **Step 1: 增加圆孔采集状态和后续帧等待**

在节点中加入：

```cpp
#include <condition_variable>

std::condition_variable circle_frames_ready_;
bool circle_capture_active_ = false;
std::vector<cv::Mat> circle_capture_frames_;
```

相机回调持锁更新实时图后，仅在 `circle_capture_active_` 且不足 15 帧时追加当前帧副本；达到 15 帧后通知条件变量。

新增：

```cpp
bool CaptureFreshCircleFrames(std::vector<cv::Mat>* frames,
                              std::string* status);
```

该函数拒绝并发采集，清空旧临时帧，等待最多 5 秒，把收满的 15 帧交换到局部输出；所有返回路径都解除 active 状态并清空共享容器。

- [ ] **Step 2: 把原正方形代码保持为独立分支**

`HandlePickCapture` 先解析：

```cpp
const std::string method = Param(request, "pixel_method", "square");
if (method != "square" && method != "circle_middle") {
  return JsonError(400, "invalid pixel_method", "bad_request");
}
```

`square` 分支保留当前 `latest_frame_`、`PickOptionsFromRequest`、`ExtractPickSquares`、四张图和多点 `UpsertSourcePoint` 的代码，不修改默认行为。

- [ ] **Step 3: 实现圆孔分支的失败关闭和最终写入**

圆孔分支：

1. 校验 `start_label` 可推进；
2. 调用 `CaptureFreshCircleFrames`；
3. 校验每帧为 `CV_8UC3` 且尺寸等于 `config_.camera.color_width × config_.camera.color_height`；
4. 调用 `ExtractCirclePickPoint`；
5. 检测失败时返回其结构化状态，不写图片和 CSV；
6. 依次检查代表帧、效果图和 Mask 的 `cv::imwrite` 返回值；
7. 只调用一次 `UpsertSourcePoint`；
8. 更新 `latest_debug_`、标记取料拟合 stale，并返回单点质量数据。

忙状态返回 HTTP 409；相机超时、尺寸错误或检测质量失败返回 HTTP 422；无会话和非法参数保持 HTTP 400；写盘或 CSV 失败返回 HTTP 500。

- [ ] **Step 4: 构建后端**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
```

Expected: `calibration_ui_node`、`circle_center_mvp_node` 和 `letbe_calibration` 构建成功，无新增编译警告。

---

### Task 3: 前端模式选择和成功后自动推进

**Files:**
- Modify: `src/letbe/web/calibration_ui/index.html`
- Modify: `src/letbe/web/calibration_ui/app.js`
- Modify: `src/letbe/web/calibration_ui/styles.css`

**Interfaces:**
- Consumes: 圆孔响应的 `next_label`，以及原有 `count`、`review_count`。
- Produces: 请求参数 `pixel_method=square|circle_middle`。

- [ ] **Step 1: 加入模式下拉框和可切换元素标识**

在取料工具栏加入：

```html
<label>像素方式
  <select id="pickPixelMethod">
    <option value="square">正方形顶面（原方案）</option>
    <option value="circle_middle">三孔中间圆（15帧）</option>
  </select>
</label>
```

给点数标签和 HSV `details` 增加稳定 id：

```html
<label id="pickCountField">点数 ...</label>
<details class="hsv" id="squareHsvPanel" open>...</details>
```

- [ ] **Step 2: 切换模式时只改变相关控件**

新增：

```javascript
function syncPickPixelMethod() {
  const circle = $("pickPixelMethod").value === "circle_middle";
  $("pickCount").disabled = circle;
  if (circle) $("pickCount").value = "1";
  $("squareHsvPanel").hidden = circle;
}
```

在 `bind()` 中监听 `change` 并初始化。切回正方形时恢复可编辑，但不自动猜测原点数。

- [ ] **Step 3: 请求发送模式，圆孔成功后推进**

`capturePick()` 请求加入：

```javascript
pixel_method: $("pickPixelMethod").value,
```

成功响应后，仅当当前模式为 `circle_middle` 且 `data.count === 1`：

```javascript
$("pickRound").value = String(Number($("pickRound").value) + 1);
$("pickStartLabel").value = data.next_label;
```

代码必须位于成功的 `post` 之后；异常进入 `safeAction` 的 catch，不执行推进。

- [ ] **Step 4: 静态前端校验**

Run:

```bash
cd /home/lhy/xarm_ws
node --check src/letbe/web/calibration_ui/app.js
```

Expected: 退出码 0，无语法错误。

---

### Task 4: 回归和现场只读验证

**Files:**
- Verify: `src/letbe/bd/runtime/bd_rect/pick_session_*/frames/`
- Verify: 当前活动会话的 `pick_pairs.csv`

**Interfaces:**
- Consumes: 编译后的标定 UI、实时 rectified 相机流。
- Produces: 可供操作者继续写机械臂位姿和拟合的单点行。

- [ ] **Step 1: 完整构建与测试**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
catkin_make run_tests_letbe
catkin_test_results build/test_results/letbe
node --check src/letbe/web/calibration_ui/app.js
```

Expected: 构建成功；所有 C++ 测试 0 errors、0 failures；JavaScript 语法检查成功。

- [ ] **Step 2: 启动标定 UI，只读采集圆孔**

在操作者确认相机已连接、木板三孔在视野内后，使用现有：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

前端选择圆孔模式并采集一次。验收：

- 请求后约 0.5 秒完成 15 帧；
- 表格只写当前一个 `pXX`；
- debug 图为三孔绿色轮廓和亚像素抗锯齿红点；
- Mask 只有三个孔；
- 成功后标签和轮次各加一；
- 会话目录没有 15 张过程帧；
- 机械臂没有因采集动作而运动。

- [ ] **Step 3: 失败关闭与旧模式回归**

遮住一个孔采集一次，确认请求失败、当前 CSV 内容和前端编号不变。恢复三孔后切回正方形模式，确认点数和 HSV 控件恢复、原多点采集入口仍调用 `square` 分支。

- [ ] **Step 4: 九点人工阶段交接**

软件验证通过后，由操作者按 `p01` 至 `p09` 逐轮摆板、插入中孔并写当前位姿。完成九行后使用现有 `拟合取料` 查看 affine/homography 结果；只有操作者确认独立位置实际对孔精度后才点击 `写入取料矩阵`。
