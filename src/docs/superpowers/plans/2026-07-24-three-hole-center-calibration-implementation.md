# 三孔中孔圆心 MVP Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 用当前相机连续 15 帧验证三孔可稳定识别，并生成中孔半径 2 px 小红点效果图。

**Architecture:** 一个无 ROS 的小型 C++ 图像模块同时提供单帧检测和 15 帧融合函数；一个薄 ROS 节点只负责收帧并保存最终图。当前不做前端、九点 CSV、标定矩阵或通用 IO 层。

**Tech Stack:** C++17、OpenCV、ROS1 Noetic、GoogleTest。

## 约束

- 输入 `/camera/color/image_rect_color`，1280×720。
- 每次在内存处理 15 帧，至少 12 帧有效；不保存 15 张过程图。
- 只输出中孔亚像素中心；左右孔仅用于三孔几何确认。
- 最终图只画 1 px 绿色孔轮廓和半径 2 px 实心红点，不画红叉。
- 中孔—左右孔中点误差不超过 1 px，15 帧中心 MAD 不超过 0.35 px。
- 失败不画红点。
- 不启动机械臂，不修改 `app.yaml` 和旧标定矩阵。
- 当前无有效 Git 元数据，不初始化仓库。

## 文件

- Create: `src/letbe/include/letbe/circle_center_mvp.h`
- Create: `src/letbe/src/circle_center_mvp.cpp`
- Create: `src/letbe/src/circle_center_mvp_node.cpp`
- Create: `src/letbe/test/test_circle_center_mvp.cpp`
- Modify: `src/letbe/CMakeLists.txt`

---

### Task 1: 用测试锁定单帧和 15 帧行为

- [ ] 在 `circle_center_mvp.h` 定义：

```cpp
struct CircleMvpOptions {
  int frame_count = 15;
  int min_valid_frames = 12;
  double min_area_px = 20.0;
  double max_area_px = 250.0;
  double min_axis_ratio = 0.75;
  double max_size_error = 0.20;
  double max_line_error = 0.10;
  double max_spacing_error = 0.20;
  double max_midpoint_error_px = 1.0;
  double outlier_distance_px = 1.0;
  double max_center_mad_px = 0.35;
};

struct CircleFrameResult {
  bool ok = false;
  std::string status;
  std::array<cv::RotatedRect, 3> holes;
  cv::Point2d center;
  double midpoint_error_px = 0.0;
  cv::Mat mask;
};

struct CircleBatchResult {
  bool ok = false;
  std::string status;
  cv::Point2d center;
  std::size_t representative_index = 0;
  int valid_frames = 0;
  double center_mad_px = 0.0;
  double center_max_error_px = 0.0;
};

CircleFrameResult DetectCircleCenter(
    const cv::Mat& bgr,
    const CircleMvpOptions& options = {});

CircleBatchResult FuseCircleCenters(
    const std::vector<CircleFrameResult>& frames,
    const CircleMvpOptions& options = {});

cv::Mat DrawCircleCenterResult(const cv::Mat& bgr,
                               const CircleFrameResult& frame,
                               const CircleBatchResult& batch);
```

- [ ] 在一个 GTest 文件中覆盖四项必要行为：

  1. 合成三孔图输出中孔；
  2. 两孔或两组同样合法的三孔排列失败；
  3. 15 帧中一个 4 px 离群点被剔除，12 帧以下失败；
  4. 当前 `raw_01.png` 找到画面中央木板的中孔。

- [ ] 把测试目标接入 CMake，先运行并确认因函数未实现而失败：

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_circle_center_mvp
```

---

### Task 2: 写满足测试的最小算法和只读相机节点

- [ ] `circle_center_mvp.cpp` 只实现：

  1. 灰度、3×3 平滑、21×21 black-hat 和 OTSU；
  2. 面积/轴比筛选与 `fitEllipse`；
  3. 枚举三孔，校验等径、共线和等间距；
  4. 唯一组合中选择几何中孔；
  5. 15 帧中位数锚点、1 px 离群剔除、内点均值和 MAD；
  6. 1 px 绿色椭圆与半径 2 px 红点。

- [ ] `circle_center_mvp_node.cpp` 只做：

  1. 订阅 rectified 图；
  2. 在内存收集并处理 15 帧；
  3. 调用融合；
  4. 选择最接近融合中心的代表帧；
  5. 成功时保存一张最终 PNG和一张最终 mask；
  6. 打印亚像素中心、有效帧数、MAD和最大偏差后退出。

节点不得包含 xArm 头文件或服务调用，也不实现 CSV、网页接口和矩阵写入。

- [ ] CMake 只增加一个库源、一个节点和一个测试目标。

- [ ] 运行：

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
catkin_make run_tests_letbe_gtest_test_circle_center_mvp
```

预期：编译成功，MVP 测试全部通过。

---

### Task 3: 当前木板现场效果

- [ ] 确认 rectified 图约 30 FPS，机械臂保持未启动。

- [ ] 运行一次节点：

```bash
source /home/lhy/xarm_ws/devel/setup.bash
rosrun letbe circle_center_mvp_node \
  _output:=/home/lhy/xarm_ws/src/letbe/bd/runtime/circle_mvp/20260724/result.png \
  _mask_output:=/home/lhy/xarm_ws/src/letbe/bd/runtime/circle_mvp/20260724/result_mask.png
```

- [ ] 验收：

  - 仅生成 `result.png` 和 `result_mask.png`；
  - 没有 15 张过程图；
  - 三个孔轮廓正确；
  - 中孔只有半径 2 px 红点；
  - 至少 12/15 帧有效；
  - MAD ≤ 0.35 px；
  - 中点误差 ≤ 1 px。

- [ ] 木板不动再运行两次，用日志比较三次融合中心；三次最大差 ≤ 0.5 px。

如门槛未通过，先报告原始测量值和效果图，只调整一个明确有证据的阈值，不扩展功能。
