# HSV 顶面分离现场联调实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 用三轮、每轮五帧的现场完整 35 块素材，量化并调准 HSV 顶面精修，使侧边不进入顶面掩膜且抓点稳定、安全地位于顶面内部。

**Architecture:** `run.html` 和现有 ROS 图像链保持连续运行；`capture_frame_node` 作为并行只读订阅者逐帧保存矫正原图。正式离线重放继续使用 `vision_top_face_replay_node`，先补充纯诊断坐标/安全距离字段，再用独立分析脚本核验素材、汇总 15 帧及计算静态五帧抖动；参数按 V、H/S、形态学/连通域、验收门限四组依次搜索，每个候选都重放全部 15 帧。

**Tech Stack:** ROS1 Noetic、C++17、OpenCV、catkin、Python 3 标准库与 `cv2`、YAML 配置、CSV/Markdown 诊断报告。

## Global Constraints

- 每轮摆放全部 35 块，共 3 轮；每轮 5 帧、间隔约 0.8 秒，共 15 帧和最多 525 个目标样本。
- 采集期间 `http://localhost:8088/run.html` 必须保持实时显示；页面冻结、手入镜、目标越界或重复空图时整轮重采。
- 曝光与增益初始保持 `15/15`，但继续由 `src/letbe/config/app.yaml` 和前端可编辑配置提供，不能写死。
- 不修改粗识别方向和 `vision.code_sample_min_on_ratio: 0.78`，除非新素材给出独立、明确的粗识别失败证据并由用户扩展范围。
- 拍照位姿 Z 保持 485。采集、离线重放与分析都不得调用机械臂运动、预检、必选、进阶或抓取接口。
- 只有 15 张图逐帧达到粗识别 35/35、精修 35/35、无明显侧面、抓点安全且静态抖动低，才可进入现场视觉预检。
- 任何机械臂运动均另行说明动作并取得现场安全确认；本计划不授权自动运动或抓取。
- 当前工作区不是 Git 仓库，因此不执行提交；每个参数候选用配置快照、SHA-256 和结果目录代替提交作为可追溯记录。

---

## File map

- Modify: `src/letbe/src/vision_report_io.cpp` — 在现有逐目标 CSV 中增加几何、抓点和边缘安全距离诊断，不改变视觉结果。
- Modify: `src/letbe/test/test_vision_report_io.cpp` — 锁定新增列、数值和异常抓点语义。
- Create: `src/letbe/tools/analyze_live_hsv_session.py` — 核验三轮素材、读取重放结果、匹配静态目标、计算抖动和生成汇总。
- Create: `src/letbe/test/test_analyze_live_hsv_session.py` — 用小型临时会话验证素材检查、严格门槛和目标匹配。
- Modify: `src/letbe/config/app.yaml` — 只在 15 帧基线完成后修改 HSV 顶面参数；保留最终被选参数。
- Create at runtime: `src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01/` — 本次原始现场素材、清单、基线配置、候选配置和结论。
- Create at runtime: `/tmp/letbe_live_tuning_replay_20260714_live_hsv_01_*` — 与输入完全分离、后缀编码参数值的重放输出。

---

### Task 1: 建立软件与现场只读基线

**Files:**
- Inspect: `src/letbe/config/app.yaml`
- Inspect: `src/letbe/launch/capture_frame.launch`
- Inspect: `src/letbe/launch/vision_top_face_replay.launch`
- Inspect: `src/letbe/COMMON_COMMANDS.md`

**Interfaces:**
- Consumes: 当前 ROS master、`/camera/color/image_rect_color`、端口 8088 的运行前端。
- Produces: 一份不触发运动的基线状态记录，以及开始采集前的明确安全边界。

- [ ] **Step 1: 校验关键正式配置没有漂移**

Run:

```bash
cd /home/lhy/xarm_ws
rg -n "color_exposure: 15|color_gain: 15|code_sample_min_on_ratio: 0.78|top_face_refine:|enabled: true|required: true|485\.0" src/letbe/config/app.yaml
```

Expected: 曝光、增益、内码阈值、精修硬门槛和 485 拍照高度全部能在正式配置中找到；任一项不符时停止现场采集并先报告差异。

- [ ] **Step 2: 运行现有回归作为调参前软件基线**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
catkin_make run_tests_letbe
catkin_test_results --verbose build/test_results/letbe
```

Expected: 编译成功，测试汇总为 0 errors、0 failures、0 skipped；已知基线为 162 tests。

- [ ] **Step 3: 只读检查实时链路**

Run:

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
rosnode list
rostopic info /camera/color/image_rect_color
rostopic hz -w 30 /camera/color/image_rect_color
curl -fsS -o /dev/null http://127.0.0.1:8088/run.html
```

Expected: `calibration_ui_node`、相机和 `image_proc` 相关节点存在；矫正彩色图持续发布且接近配置的 30 FPS；页面返回成功。此步骤只查询 ROS 图，不调用任何服务。

- [ ] **Step 4: 让用户在浏览器中确认实时图像**

明确通知用户：保持 `run.html` 打开，确认画面不是冻结帧、全部方块可见、工作区没有手或遮挡。只有用户回复确认，Task 4 的第一轮采集才能开始。

---

### Task 2: 给离线诊断增加抓点安全与坐标字段

**Files:**
- Modify: `src/letbe/src/vision_report_io.cpp`
- Modify: `src/letbe/test/test_vision_report_io.cpp`

**Interfaces:**
- Consumes: `Target.coarse_rect`、`Target.top_face.refined_rect`、`Target.top_face.roi`、`Target.top_face.refined_mask_roi`、`Target.pick_point`。
- Produces: `top_face_diagnostics.csv` 新列 `coarse_center_x/y`、`refined_center_x/y`、`refined_short_side_px`、`pick_x/y`、`pick_edge_distance_px`、`pick_edge_distance_short_side_ratio`。

- [ ] **Step 1: 写失败测试锁定新增列及安全距离**

在 `VisionReportIoTest.SavesStructuredTopFaceDiagnostics` 的绿色目标夹具中加入：

```cpp
green.coarse_rect = cv::RotatedRect(cv::Point2f(14.0f, 14.0f),
                                    cv::Size2f(10.0f, 8.0f), 0.0f);
green.top_face.roi = cv::Rect(10, 10, 8, 8);
green.top_face.refined_rect = cv::RotatedRect(
    cv::Point2f(14.0f, 14.0f), cv::Size2f(6.0f, 6.0f), 0.0f);
green.top_face.refined_mask_roi =
    cv::Mat(8, 8, CV_8UC1, cv::Scalar(255));
green.pick_point = cv::Point2d(14.0, 14.0);
```

把期望 CSV 表头扩展为：

```cpp
"refined_raw_status,refined_status,refined_updown,"
"coarse_center_x,coarse_center_y,refined_center_x,refined_center_y,"
"refined_short_side_px,pick_x,pick_y,pick_edge_distance_px,"
"pick_edge_distance_short_side_ratio\n"
```

并断言绿色数据行包含 `14,14,14,14,6,14,14`，边缘距离为正数且比例为有限值。

- [ ] **Step 2: 运行测试确认 RED**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_vision_report_io
catkin_test_results --verbose build/test_results/letbe/gtest-test_vision_report_io.xml
```

Expected: 测试因新增表头/数据列尚不存在而失败；不能只依据 `catkin_make` 外层退出码判断 RED。

- [ ] **Step 3: 实现掩膜内抓点到边缘的诊断距离**

在 `vision_report_io.cpp` 增加 `#include <opencv2/imgproc.hpp>`，并在匿名命名空间增加：

```cpp
struct PickSafety {
  double edge_distance_px = 0.0;
  double edge_distance_short_side_ratio = 0.0;
};

PickSafety MeasurePickSafety(const Target& target) {
  PickSafety safety;
  const cv::Mat& mask = target.top_face.refined_mask_roi;
  const double short_side = std::min(target.top_face.refined_rect.size.width,
                                     target.top_face.refined_rect.size.height);
  if (mask.empty() || mask.type() != CV_8UC1 || short_side <= 0.0) {
    return safety;
  }
  const cv::Point local(cvRound(target.pick_point.x - target.top_face.roi.x),
                        cvRound(target.pick_point.y - target.top_face.roi.y));
  if (local.x < 0 || local.y < 0 || local.x >= mask.cols ||
      local.y >= mask.rows || mask.at<unsigned char>(local) == 0) {
    return safety;
  }
  cv::Mat padded;
  cv::copyMakeBorder(mask, padded, 1, 1, 1, 1, cv::BORDER_CONSTANT,
                     cv::Scalar(0));
  cv::Mat distance;
  cv::distanceTransform(padded, distance, cv::DIST_L2, cv::DIST_MASK_PRECISE);
  safety.edge_distance_px = distance.at<float>(local.y + 1, local.x + 1);
  safety.edge_distance_short_side_ratio =
      safety.edge_distance_px / short_side;
  return safety;
}
```

在每个目标写 CSV 前计算 `const PickSafety pick_safety = MeasurePickSafety(target);`，将上述九个字段按接口顺序追加到表头和每行末尾。该函数只读取已完成的识别结果，不写回 `Target`，因此不改变正式视觉和执行门槛。

- [ ] **Step 4: 增加抓点在掩膜外时返回零的测试**

复制一个目标，把 `pick_point` 设为 ROI 外的 `cv::Point2d(100.0, 100.0)` 后保存，断言两项安全距离都是 `0`；这将“无法证明安全”解释为零余量，不产生 NaN 或异常。

- [ ] **Step 5: 运行聚焦测试与全量回归**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_vision_report_io
catkin_test_results --verbose build/test_results/letbe/gtest-test_vision_report_io.xml
catkin_make run_tests_letbe
catkin_test_results --verbose build/test_results/letbe
catkin_make --pkg letbe
```

Expected: 聚焦测试和全量测试均为 0 failures，软件重新编译成功。

---

### Task 3: 增加现场素材和重放结果分析工具

**Files:**
- Create: `src/letbe/tools/analyze_live_hsv_session.py`
- Create: `src/letbe/test/test_analyze_live_hsv_session.py`

**Interfaces:**
- Consumes: 会话目录中的 `round_01..03/frame_01..05/01_raw_rectified.png`、重放根目录的 `replay_summary.csv` 和逐帧 `top_face_diagnostics.csv`。
- Produces: 命令 `validate-captures` 与 `analyze-replay`；后者写 `live_tuning_summary.csv` 和 `live_tuning_summary.md` 并以非零退出码拒绝硬门槛失败。

- [ ] **Step 1: 写素材核验失败测试**

使用 `unittest.TemporaryDirectory` 和 `cv2.imwrite` 构造三轮、每轮五张 1280×720 彩色图；测试以下行为：

```python
def test_validate_captures_accepts_three_complete_distinct_rounds(self):
    report = tuning.validate_captures(self.session_root)
    self.assertEqual(15, report.frame_count)
    self.assertEqual((1280, 720), report.image_size)
    self.assertEqual([], report.errors)

def test_validate_captures_rejects_duplicate_frame_in_same_round(self):
    shutil.copyfile(self.frame_1, self.frame_2)
    report = tuning.validate_captures(self.session_root)
    self.assertIn("duplicate image content", "\n".join(report.errors))

def test_validate_captures_rejects_wrong_count_or_resolution(self):
    self.frame_5.unlink()
    report = tuning.validate_captures(self.session_root)
    self.assertIn("expected 5 frames", "\n".join(report.errors))
```

- [ ] **Step 2: 写重放硬门槛与静态匹配失败测试**

构造两轮简化 CSV 夹具，并锁定：

```python
def test_analyze_requires_35_of_35_for_every_frame(self):
    result = tuning.analyze_replay(self.session_root, self.replay_root)
    self.assertFalse(result.passed)
    self.assertIn("refinement_succeeded=34", result.failures[0])

def test_match_uses_color_status_then_nearest_position(self):
    matches = tuning.match_static_targets(reference_rows, current_rows)
    self.assertEqual(reference_rows[0]["index"], matches[0][0]["index"])
    self.assertLess(matches[0][2], 2.0)

def test_zero_edge_distance_is_never_safe(self):
    result = tuning.analyze_replay(self.session_root, self.replay_root)
    self.assertIn("pick edge safety is zero", "\n".join(result.failures))
```

- [ ] **Step 3: 运行 Python 测试确认 RED**

Run:

```bash
cd /home/lhy/xarm_ws
python3 -m unittest -v src/letbe/test/test_analyze_live_hsv_session.py
```

Expected: 因分析模块尚不存在而失败。

- [ ] **Step 4: 实现素材核验接口**

实现以下稳定接口：

```python
@dataclasses.dataclass
class CaptureValidation:
    frame_count: int
    image_size: Optional[Tuple[int, int]]
    errors: List[str]

def validate_captures(session_root: pathlib.Path,
                      completed_rounds: int = 3) -> CaptureValidation:
    errors = []
    sizes = set()
    frame_count = 0
    for round_index in range(1, completed_rounds + 1):
        hashes = set()
        mtimes = []
        paths = [session_root / "round_{:02d}".format(round_index) /
                 "frame_{:02d}".format(frame_index) /
                 "01_raw_rectified.png" for frame_index in range(1, 6)]
        existing = [path for path in paths if path.is_file()]
        if len(existing) != 5:
            errors.append("round_{:02d}: expected 5 frames, found {}".format(
                round_index, len(existing)))
        for path in existing:
            image = cv2.imread(str(path), cv2.IMREAD_COLOR)
            if image is None:
                errors.append("{}: unreadable image".format(path))
                continue
            frame_count += 1
            sizes.add((image.shape[1], image.shape[0]))
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            if digest in hashes:
                errors.append("{}: duplicate image content".format(path))
            hashes.add(digest)
            mtimes.append(path.stat().st_mtime_ns)
        if mtimes != sorted(mtimes) or len(mtimes) != len(set(mtimes)):
            errors.append("round_{:02d}: mtimes are not strictly increasing".format(
                round_index))
    if len(sizes) > 1:
        errors.append("capture resolutions differ: {}".format(sorted(sizes)))
    image_size = next(iter(sizes)) if len(sizes) == 1 else None
    return CaptureValidation(frame_count, image_size, errors)
```

文件顶部明确导入 `argparse`、`csv`、`dataclasses`、`hashlib`、`math`、`pathlib`、`statistics`、`sys`、`cv2` 以及 `typing` 中的 `Dict`、`List`、`Optional`、`Sequence`、`Tuple`。

CLI：

```bash
python3 src/letbe/tools/analyze_live_hsv_session.py validate-captures \
  --session-root src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01
```

无错误时打印 `PASS captures=15 size=1280x720` 并退出 0；否则逐行打印 `FAIL ...` 并退出 2。命令同时接受 `--completed-rounds 1` 或 `--completed-rounds 2`，分别只要求已经采完的前一轮或前两轮，供轮次间校验使用。

- [ ] **Step 5: 实现重放分析、匹配与抖动计算**

实现以下接口和确定性规则：

```python
@dataclasses.dataclass
class ReplayAnalysis:
    passed: bool
    frame_count: int
    target_count: int
    failures: List[str]
    max_pick_jitter_px: float
    max_pick_jitter_short_side_ratio: float
    min_pick_edge_ratio: float

def match_static_targets(reference_rows, current_rows):
    # 只允许 color、refined_status、refined_updown 相同的候选；
    # 以 coarse_center 欧氏距离从小到大贪心匹配，候选距离不得超过
    # reference refined_short_side_px 的 0.5；候选并列或缺失即报歧义。

def analyze_replay(session_root: pathlib.Path,
                   replay_root: pathlib.Path) -> ReplayAnalysis:
    # 逐帧要求 total_targets=35、attempted=35、succeeded=35、failed=0、
    # execution_ready=true；再读取 35 行诊断 CSV。
    # 每轮以 frame_01 为参照匹配其余 4 帧；每个目标以五帧 pick_x/y 中位数
    # 为中心，计算最大欧氏距离及其相对 refined_short_side 的比例。
```

自动数值门槛固定为：静态五帧最大抓点抖动同时不超过 2.0 px 和对应短边的 0.03；每个抓点到精修掩膜边缘的距离必须大于 0，且最小比例至少为短边的 0.15。侧边是否明显进入掩膜仍须人工看图，不由数值门槛替代。

CLI：

```bash
python3 src/letbe/tools/analyze_live_hsv_session.py analyze-replay \
  --session-root src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01 \
  --replay-root /tmp/letbe_live_tuning_replay_20260714_live_hsv_01_baseline
```

分析器在重放根目录写两份汇总并打印每帧门槛、每轮抖动、最小安全余量和失败分布；硬门槛不通过时退出 3。

- [ ] **Step 6: 运行分析工具测试与代码语法检查**

Run:

```bash
cd /home/lhy/xarm_ws
python3 -m py_compile src/letbe/tools/analyze_live_hsv_session.py
python3 -m unittest -v src/letbe/test/test_analyze_live_hsv_session.py
```

Expected: 语法检查成功，全部 Python 单元测试通过。

---

### Task 4: 逐轮采集十五张现场矫正原图

**Files:**
- Create: `src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01/round_01..03/frame_01..05/01_raw_rectified.png`
- Create: `src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01/manifest.md`
- Create: `src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01/configs/baseline_app.yaml`

**Interfaces:**
- Consumes: 用户通过实时图确认过的静态摆放、`/camera/color/image_rect_color`。
- Produces: 15 张不覆盖、可重放的矫正原图及采集清单。

- [ ] **Step 1: 创建唯一会话目录并快照基线配置**

Run:

```bash
cd /home/lhy/xarm_ws
test ! -e src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01
mkdir -p src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01/configs
```

Expected: 固定会话目录不存在历史图片。随后使用 `apply_patch` 新增 `configs/baseline_app.yaml`，内容与当时正式 `app.yaml` 完全一致；运行 `sha256sum` 并把结果用 `apply_patch` 写入 `manifest.md`。不使用重定向或临时 shell 写文件。

- [ ] **Step 2: 第一轮采集检查点**

通知用户摆放全部 35 块并从 `run.html` 确认全部在视野内。收到用户明确确认后，只读复查图像话题；然后对 `frame_01` 到 `frame_05` 分别执行一次：

```bash
roslaunch letbe capture_frame.launch output:=/home/lhy/xarm_ws/src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01/round_01/frame_01/01_raw_rectified.png
```

五次调用的帧目录依次递增，调用之间保持约 0.8 秒。每次必须看到 `saved frame:` 且节点自行退出；不要并行启动同名采集节点。

- [ ] **Step 3: 核验第一轮后才允许换摆法**

Run:

```bash
python3 src/letbe/tools/analyze_live_hsv_session.py validate-captures \
  --session-root src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01 \
  --completed-rounds 1
```

Expected: `PASS captures=5 size=1280x720`。只有此结果和用户目视确认都成立，才通知“第一轮有效，可以换第二轮”；否则删除判废轮次目录前先保留异常说明，再重采完整五帧。

- [ ] **Step 4: 第二轮采集检查点**

用户换成明显不同的布局、保持全部 35 块并回复确认后，按 Step 2 的方式写入 `round_02/frame_01..05`。运行 `validate-captures --completed-rounds 2`，预期 `PASS captures=10 size=1280x720`，随后才允许换第三轮。

- [ ] **Step 5: 第三轮采集检查点**

用户再次换成明显不同布局并回复确认后，按 Step 2 写入 `round_03/frame_01..05`。运行完整核验：

```bash
python3 src/letbe/tools/analyze_live_hsv_session.py validate-captures \
  --session-root src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01
```

Expected: `PASS captures=15 size=1280x720`。

- [ ] **Step 6: 完成素材清单**

`manifest.md` 必须列出会话时间、相机话题、分辨率、曝光 15、增益 15、三轮各五张文件的时间和 SHA-256、用户目视确认、任何废弃重采原因，以及“采集过程未调用机械臂服务”。

---

### Task 5: 生成当前参数的十五帧基线

**Files:**
- Read: `src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01/`
- Create: `/tmp/letbe_live_tuning_replay_20260714_live_hsv_01_baseline/`
- Modify: 会话 `manifest.md`

**Interfaces:**
- Consumes: 15 张已通过核验的原图和正式 `app.yaml`。
- Produces: 基线 `replay_summary.csv`、逐帧掩膜/叠加图、诊断 CSV、量化汇总与失败分类。

- [ ] **Step 1: 确认输入输出互不包含且输出尚不存在**

Run:

```bash
realpath src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01
realpath -m /tmp/letbe_live_tuning_replay_20260714_live_hsv_01_baseline
test ! -e /tmp/letbe_live_tuning_replay_20260714_live_hsv_01_baseline
```

Expected: 输出位于 `/tmp`，不在输入树内且是全新的目录。

- [ ] **Step 2: 用正式流程重放全部十五帧**

Run:

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe vision_top_face_replay.launch \
  input_root:=/home/lhy/xarm_ws/src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01 \
  output_root:=/tmp/letbe_live_tuning_replay_20260714_live_hsv_01_baseline
```

Expected: 日志为 `processed=15 errors=0`；即使业务门槛失败，只要每帧处理与报告保存成功，进程也可正常结束，业务失败由下一步 CSV 分析判断。

- [ ] **Step 3: 运行严格汇总**

Run:

```bash
python3 src/letbe/tools/analyze_live_hsv_session.py analyze-replay \
  --session-root src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01 \
  --replay-root /tmp/letbe_live_tuning_replay_20260714_live_hsv_01_baseline
```

Expected: 得到 15 帧总数、525 个目标上限、逐颜色失败码、面积比例、组件比例、中心偏移、抓点安全距离和三轮静态抖动；不把当前参数未通过误报为程序错误。

- [ ] **Step 4: 人工逐帧审查侧面污染**

逐帧同时查看 `00_raw.png`、`07_topface.png`、`08_annotated.png` 以及失败或边缘目标的 `_candidate.png`、`_hsv.png`、`_refined.png`。在会话清单中记录：颜色、轮次/帧、目标编号、侧面方向、掩膜是否覆盖侧面、抓点偏移方向。自动统计通过但肉眼仍框入明显侧面时，仍判失败。

---

### Task 6: 按固定顺序搜索并筛选 HSV 参数

**Files:**
- Modify: `src/letbe/config/app.yaml`
- Create: `src/letbe/vision_report/live_tuning/session_20260714_live_hsv_01/configs/` 下按实值命名的候选，例如 `candidate_v_hv210_vl08_vu06.yaml`。
- Create: `/tmp/letbe_live_tuning_replay_20260714_live_hsv_01_*`，后缀使用同样的参数实值，例如 `_v_hv210_vl08_vu06`。
- Modify: 会话 `manifest.md`

**Interfaces:**
- Consumes: 基线 15 帧诊断分布和人工侧面标注。
- Produces: 每次只变化一个参数组、全量重放可追溯的候选序列，以及一套通过数值和人工审查的最终参数。

- [ ] **Step 1: 固化候选评判顺序**

每个候选先要求 `processed=15 errors=0`，再按以下字典序比较：粗识别不低于 35；精修失败数更少；明显侧面目标更少；最小边缘安全比例更大；最大静态抖动更小。任何粗识别变化都作为独立异常，不归因于 HSV。候选配置、SHA-256、重放目录、数值汇总和人工结论全部写入清单。

- [ ] **Step 2: 搜索 V/高亮参数组**

只改变：

```text
highlight_v_max: 210, 220, 230, 240, 250
v_lower_radius:   8, 12, 16, 20, 24
v_upper_radius:   6, 10, 14
```

先用诊断中的 `dominant_v` 与顶/侧面抽样排除会截掉顶面峰值的组合，再对保留组合重放全部 15 帧。选出唯一最佳 V 组并固定；若并列，选择半径更小且最小安全距离更大的组合。

- [ ] **Step 3: 搜索 H/S 参数组**

固定最佳 V 组，只改变：

```text
default_h_radius: 8, 12, 16, 20
default_s_radius: 8, 12, 16, 20
red_h_radius:     6, 9, 12, 15
red_s_radius:     6, 9, 12, 15
```

普通颜色与红色分别筛选，但写入同一 H/S 候选快照。所有保留候选仍重放 15 帧；不允许只用单颜色局部图直接定案。

- [ ] **Step 4: 搜索形态学和连通域参数组**

固定 V 与 H/S，只改变：

```text
close_kernel: 1, 3, 5
open_kernel:  1, 3, 5
min_largest_component_ratio: 0.70, 0.80, 0.90
max_second_component_ratio:  0.05, 0.10, 0.15
```

核必须为奇数。先筛选九种形态学组合，再在最佳掩膜形状上筛选组件门槛；门槛只能拒绝破碎结果，不能把仍含侧面的掩膜标成正确。

- [ ] **Step 5: 只在掩膜正确后收紧面积和中心门槛**

分别按 ORANGE、五种 coded color、RED 汇总正确掩膜的 `area_ratio`。每类下限取正确样本最小值向下留 `0.03` 余量、上限取最大值向上留 `0.03` 余量，并限制在 `[0.05, 1.05]`；`max_center_shift_short_side_ratio` 取正确样本最大值加 `0.03`，但不得大于当前安全上限 `0.35`。用算出的精确值写入配置并重放全部 15 帧。

- [ ] **Step 6: 对最终候选运行严格分析和人工复核**

Expected:

```text
15/15 frames: total_targets=35
15/15 frames: refinement_attempted=35
15/15 frames: refinement_succeeded=35
15/15 frames: refinement_failed=0
max static pick jitter <= 2.0 px and <= 0.03 short-side ratio
min pick-edge distance > 0 and >= 0.15 short-side ratio
manual side-face contamination count = 0
```

若不存在满足全部条件的一套参数，停止扩大门限，按颜色/光照位置/失败阶段给出证据，并请用户决定分颜色配置、调整打光或扩展算法。

- [ ] **Step 7: 保存最终配置与可回退基线**

把最终 `app.yaml` 复制为 `configs/final_app.yaml`，记录其 SHA-256；再次确认 `code_sample_min_on_ratio` 仍为 `0.78`、曝光/增益仍为 `15/15`、拍照 Z 仍为 485。基线配置必须继续保留，不能覆盖。

---

### Task 7: 完成软件回归与现场只读视觉预检

**Files:**
- Verify: `src/letbe/config/app.yaml`
- Modify: 会话 `manifest.md`
- Create: 会话最终结论 `final_report.md`

**Interfaces:**
- Consumes: 最终 HSV 配置和通过的 15 帧结果。
- Produces: 软件回归证据、现场实时一致性证据和明确的后续运动授权边界。

- [ ] **Step 1: 运行最终软件回归**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
catkin_make run_tests_letbe
catkin_test_results --verbose build/test_results/letbe
python3 -m unittest -v src/letbe/test/test_analyze_live_hsv_session.py
```

Expected: C++ 与 Python 测试全部通过，0 errors、0 failures、0 skipped。

- [ ] **Step 2: 从全新输出目录重放最终参数**

使用 `/tmp/letbe_live_tuning_replay_20260714_live_hsv_01_final_verify` 重新重放 15 帧，不能复用候选输出目录。Expected: Task 6 Step 6 的所有自动和人工标准再次成立。

- [ ] **Step 3: 请求用户批准只读视觉预检**

先说明预检只运行视觉、不移动机械臂，并请用户确认当前 35 块仍全部在实时画面中。用户批准后启动视觉预检，检查实时叠加和 HSV 掩膜是否与离线最终结果一致；结束后立即停止预检进程，保持 `run.html` 可用。

- [ ] **Step 4: 写最终报告**

`final_report.md` 必须包含：会话目录、三轮 15 帧清单、基线与最终参数差异、每个候选的结果索引、最终 15 帧统计、按颜色的安全距离与抖动、人工侧面复核结论、测试结果、曝光/增益 15/15、拍照 Z=485、内码阈值 0.78，以及“未执行机械臂运动/抓取”。

- [ ] **Step 5: 在任何运动验证前停止并单独征求授权**

只有用户看过现场预检并明确希望继续时，才另拟机械臂动作步骤；说明目标姿态、速度、是否下降/抓取，并再次确认人员与障碍物离开工作区。本计划到此完成，不把视觉通过自动解释为抓取授权。
