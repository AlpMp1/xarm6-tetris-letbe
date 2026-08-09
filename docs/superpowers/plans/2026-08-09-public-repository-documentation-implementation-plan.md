# Public Repository Documentation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把 `xarm6-tetris-letbe` 整理成一个以当前工程为中心、可递归克隆、可构建、可通过单一前端入口操作的 MIT 开源项目。

**Architecture:** 根 README 提供五分钟项目入口，`docs/` 按安装、架构、配置、标定、视觉、策略、运动、操作、安全、排障和测试划分权威内容；包内 README 只承担就近索引。先用仓库契约测试固定许可证、安全默认值和路径可移植性，再迁移有效知识并删除历史过程材料。

**Tech Stack:** Markdown、ROS1 Noetic、catkin、C++17、GoogleTest、JavaScript 静态检查、Git submodule。

## Global Constraints

- 详细文档以中文为唯一权威版本；根 README 只增加简短英文摘要。
- 项目本体使用 MIT License；第三方子模块继续遵循上游许可证。
- 主操作入口固定为 `roslaunch letbe calibration_ui.launch` 和 `http://localhost:8088/run.html`。
- 所有描述必须能追溯到当前源码、launch、配置或实测验证，不能写理想化但不存在的流程。
- 公共默认配置必须保持 IP 为空、`dry_run=true`、J6 安全开启、关节传送关闭且预检开启。
- 不修改视觉、策略、标定数学或机械臂运动语义。
- 不覆盖 `/home/lhy/xarm_ws/.worktrees/j6-joint-transfer/src/letbe/config/app.yaml` 的用户未提交修改。
- 不把标定会话图片、CSV、运行日志或报告产物加入版本控制。
- 最终公开树不保留 `docs/superpowers/`、`src/docs/superpowers/`、按日期验证报告或旧工程迁移说明。

---

## File Responsibility Map

**Create**

- `LICENSE`：项目本体 MIT 许可证全文。
- `docs/01-installation.md`：环境、递归克隆、依赖、构建和首次检查。
- `docs/02-architecture.md`：当前节点、数据流、ROS 接口和模块边界。
- `docs/03-configuration.md`：`app.yaml` 分组、默认值、修改入口和生效方式。
- `docs/04-calibration.md`：四组标定、数据采集、拟合、回填和验收。
- `docs/05-vision.md`：35 块识别、顶面精修、托盘定位、抓点和方向。
- `docs/06-strategy.md`：必选/进阶策略、34 步语义和路径优化。
- `docs/07-motion-and-j6.md`：抓放状态机、连续角、解缠、预检和关节传送。
- `docs/08-operation.md`：一个前端入口下的完整操作顺序。
- `docs/09-safety.md`：实机前置条件、硬限、急停和速度阶梯。
- `docs/10-troubleshooting.md`：按现场现象组织的诊断路径。
- `docs/11-testing.md`：自动测试、当前结果和实机验收边界。
- `docs/development-tools.md`：标定、视觉报告和速度实验工具索引。
- `src/letbe/test/test_public_repository_contract.cpp`：许可证、配置、路径和公开入口契约。

**Rewrite**

- `README.md`：公开项目总入口。
- `src/letbe/README.md`：ROS 包本地索引。
- `src/letbe/bd/README.md`：标定可执行文件、模板和运行目录索引。
- `src/letbe/speed_report/README.md`：速度工具特有接口和产物。
- `src/letbe/vision_report/README.md`：视觉报告工具特有接口和产物。
- `src/letbe/vision_report_images/README.md`：运行输出目录说明。

**Modify**

- `src/letbe/CMakeLists.txt`：注册公开仓库契约测试和测试路径定义。
- `src/letbe/package.xml`：MIT 与公开维护者身份。
- `src/letbe/config/app.yaml`：安全公共默认值、可移植输出目录和当前工程措辞。
- `src/letbe/src/calibration_ui_node.cpp`：移除本机绝对路径兜底值。
- `src/letbe/src/speed_report_compare_node.cpp`：移除本机绝对输出目录兜底值。

**Delete after migration**

- `src/letbe/COMMON_COMMANDS.md`
- `src/letbe/DEBUG_COMMANDS.md`
- `src/letbe/bd/CAMERA_RECTIFIED_SETUP.md`
- `src/letbe/bd/HIGH_PRECISION_RECTIFIED_CALIBRATION.md`
- `src/letbe/bd/RAW_IMAGE_CALIBRATION.md`
- `src/letbe/bd/REQUIRED_COLOR_DIVERSITY_PLAN.md`
- `src/letbe/bd/STABLE_REFERENCE_POINTS.md`
- `src/letbe/bd/TOP_FACE_CENTER_DEBUG.md`
- `docs/superpowers/`
- `src/docs/superpowers/`
- `docs/verification/`

---

### Task 1: 固定许可证、安全默认值和可移植路径契约

**Files:**

- Create: `LICENSE`
- Create: `src/letbe/test/test_public_repository_contract.cpp`
- Modify: `src/letbe/CMakeLists.txt`
- Modify: `src/letbe/package.xml`
- Modify: `src/letbe/config/app.yaml`
- Modify: `src/letbe/src/calibration_ui_node.cpp`
- Modify: `src/letbe/src/speed_report_compare_node.cpp`

**Interfaces:**

- Consumes: 当前 `app.yaml` 字段名、ROS 包路径 `ros::package::getPath("letbe")`、现有 launch 参数覆盖规则。
- Produces: MIT 元数据、安全默认配置和不依赖 `/home/lhy/xarm_ws` 的运行兜底值；后续文档可以准确引用这些公共契约。

- [ ] **Step 1: 写失败的公开仓库契约测试**

新增 `test_public_repository_contract.cpp`，使用统一 `ReadFile` 和 `CountToken` helper，至少包含以下断言：

```cpp
#include <fstream>
#include <iterator>
#include <string>

#include <gtest/gtest.h>

std::string ReadFile(const std::string& path) {
  std::ifstream input(path);
  return std::string(std::istreambuf_iterator<char>(input),
                     std::istreambuf_iterator<char>());
}

std::size_t CountToken(const std::string& source,
                       const std::string& token) {
  std::size_t count = 0;
  std::size_t offset = 0;
  while ((offset = source.find(token, offset)) != std::string::npos) {
    ++count;
    offset += token.size();
  }
  return count;
}

TEST(PublicRepositoryContract, UsesMitLicenseAndPublicMaintainer) {
  const std::string license = ReadFile(LETBE_ROOT_LICENSE_PATH);
  const std::string package = ReadFile(LETBE_PACKAGE_XML_PATH);
  EXPECT_NE(license.find("MIT License"), std::string::npos);
  EXPECT_NE(license.find("Permission is hereby granted"), std::string::npos);
  EXPECT_NE(package.find("<license>MIT</license>"), std::string::npos);
  EXPECT_NE(package.find("AlpMp1@users.noreply.github.com"), std::string::npos);
  EXPECT_EQ(package.find("maintainer@example.com"), std::string::npos);
}

TEST(PublicRepositoryContract, KeepsRobotDefaultsSafe) {
  const std::string config = ReadFile(LETBE_APP_CONFIG_PATH);
  EXPECT_NE(config.find("ip_address: \"\""), std::string::npos);
  EXPECT_NE(config.find("dry_run: true"), std::string::npos);
  EXPECT_NE(config.find("safety_enabled: true"), std::string::npos);
  EXPECT_NE(config.find("transfer_motion:\n  enabled: false"),
            std::string::npos);
  EXPECT_NE(config.find("preflight_enabled: true"), std::string::npos);
  EXPECT_EQ(CountToken(config, "stable_green_enabled:"), 1U);
}

TEST(PublicRepositoryContract, ContainsNoDeveloperWorkspaceDefaults) {
  for (const char* path : {LETBE_APP_CONFIG_PATH,
                           LETBE_CALIBRATION_UI_SOURCE_PATH,
                           LETBE_SPEED_REPORT_SOURCE_PATH}) {
    EXPECT_EQ(ReadFile(path).find("/home/lhy/xarm_ws"), std::string::npos)
        << path;
  }
}
```

在 `CMakeLists.txt` 中注册测试，并定义根目录与源文件绝对路径：

```cmake
catkin_add_gtest(test_public_repository_contract
                 test/test_public_repository_contract.cpp)
if(TARGET test_public_repository_contract)
  target_compile_definitions(test_public_repository_contract PRIVATE
    LETBE_ROOT_LICENSE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../LICENSE"
    LETBE_PACKAGE_XML_PATH="${CMAKE_CURRENT_SOURCE_DIR}/package.xml"
    LETBE_APP_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/app.yaml"
    LETBE_CALIBRATION_UI_SOURCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/src/calibration_ui_node.cpp"
    LETBE_SPEED_REPORT_SOURCE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/src/speed_report_compare_node.cpp")
endif()
```

- [ ] **Step 2: 运行测试并确认它因当前公开契约缺失而失败**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe -DCATKIN_ENABLE_TESTING=ON -j2
catkin_make run_tests_letbe_gtest_test_public_repository_contract -j2
catkin_test_results build/test_results/letbe
```

Expected: FAIL，至少报告 `LICENSE` 不存在、占位维护者、绝对路径和重复
`stable_green_enabled`。

- [ ] **Step 3: 实现 MIT、公开维护者和安全配置**

新增标准 MIT License，版权行固定为：

```text
Copyright (c) 2026 AlpMp1
```

`package.xml` 固定为：

```xml
<maintainer email="AlpMp1@users.noreply.github.com">AlpMp1</maintainer>
<license>MIT</license>
```

`app.yaml` 保持以下行为值：

```yaml
robot:
  ip_address: ""

j6_control:
  safety_enabled: true
  auto_unwind_enabled: true
  continuity_enabled: true
  formal_run_requires_safety: true

transfer_motion:
  enabled: false
  mode: "cartesian"
  preflight_enabled: true

execution:
  dry_run: true
  timing_report_output_dir: "/tmp/letbe_speed_report"
```

删除重复的 `stable_green_enabled`，把标定系数注释改为“当前设备示例基线，换相机、
末端安装或工作台后必须重新验证”。把“旧工程”“Re5”“第一版”“原参考工程”等叙事
改成当前行为说明；配置 token `legacy` 是有效模式名，不能重命名。

- [ ] **Step 4: 实现可移植的 C++ 兜底路径**

`calibration_ui_node.cpp` 在 `Init()` 中基于当前 ROS 包生成默认路径：

```cpp
const std::string package_root = ros::package::getPath("letbe");
pnh_.param("web_root", web_root_,
           package_root + "/web/calibration_ui");
pnh_.param("bd_rect_root", bd_rect_root_,
           package_root + "/bd/runtime/bd_rect");
pnh_.param("app_config_path", app_config_path_,
           package_root + "/config/app.yaml");
```

如果 `package_root` 为空，记录错误并返回 `false`，不能拼出以 `/web` 开头的无效路径。

`speed_report_compare_node.cpp` 默认输出固定改成：

```cpp
std::string output_root_ = "/tmp/letbe_speed_report";
```

launch 中现有 `$(find letbe)` 参数继续优先覆盖，不改变正式行为。

- [ ] **Step 5: 运行聚焦测试并确认通过**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe -DCATKIN_ENABLE_TESTING=ON -j2
catkin_make run_tests_letbe_gtest_test_public_repository_contract -j2
catkin_make run_tests_letbe_gtest_test_calibration_ui_workspace_inheritance -j2
catkin_make run_tests_letbe_gtest_test_j6_runtime_config -j2
catkin_test_results build/test_results/letbe
```

Expected: 0 errors、0 failures。

- [ ] **Step 6: 提交公共契约**

```bash
git add LICENSE src/letbe/CMakeLists.txt src/letbe/package.xml \
  src/letbe/config/app.yaml src/letbe/src/calibration_ui_node.cpp \
  src/letbe/src/speed_report_compare_node.cpp \
  src/letbe/test/test_public_repository_contract.cpp
git commit -m "docs: establish public repository contract"
```

---

### Task 2: 重写项目入口、安装和架构文档

**Files:**

- Rewrite: `README.md`
- Create: `docs/01-installation.md`
- Create: `docs/02-architecture.md`
- Rewrite: `src/letbe/README.md`

**Interfaces:**

- Consumes: `calibration_ui.launch`、`full_system.launch`、`.gitmodules`、`package.xml`、
  `planner_node`、`move_service_node` 和 Task 1 的公共默认值。
- Produces: 外部读者的唯一项目入口和后续所有专题文档的导航骨架。

- [ ] **Step 1: 写根 README 的完整结构**

根 README 使用以下一级/二级结构，不增加徽章或尚不存在的功能：

```markdown
# xArm6 Tetris Letbe

[中文项目摘要]
[English summary and link to Chinese documentation]

## 项目能力
## 系统组成
## 硬件与软件环境
## 快速开始
### 1. 递归克隆
### 2. 编译
### 3. 启动统一前端
### 4. 在页面中完成运行准备
## 安全提示
## 文档导航
## 仓库结构
## 测试状态
## 许可证
```

“快速开始”必须原样给出：

```bash
git clone --recurse-submodules https://github.com/AlpMp1/xarm6-tetris-letbe.git
cd xarm6-tetris-letbe
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

并紧接着写 `http://localhost:8088/run.html`。明确页面内还要启动相机、rectified 和
xArm、检查状态并由操作者确认，不能写成启动命令会自动控制机械臂。

- [ ] **Step 2: 写安装文档**

`01-installation.md` 必须覆盖：

```markdown
# 安装与首次构建
## 支持环境
## 系统依赖
## 递归克隆
## 普通克隆后的子模块补全
## 编译工作空间
## 每个新终端加载环境
## 检查包和 launch
## 首次启动前端
## 常见安装问题
```

系统依赖只声明源码实际需要的 ROS Noetic、catkin、OpenCV、`cv_bridge`、
`image_transport`、`image_proc`、浏览器和子模块依赖；不编造一条未经验证的全自动
apt 安装命令。使用 `rosdep check --from-paths src --ignore-src` 作为缺失依赖诊断，
并说明第三方包可能要求上游文档中的 udev/USB 配置。

- [ ] **Step 3: 写现有工程架构文档**

`02-architecture.md` 必须包含：

```markdown
# 系统架构
## 物理布置与拍照方式
## 从前端到硬件的数据流
## 节点职责
## ROS topic
## ROS service
## 标定、视觉、策略、控制边界
## 一轮必选任务的状态变化
## 失败如何阻止执行
```

物理布置固定说明“相机安装在末端，但只在固定拍照姿态做正式识别，不是动态视觉
伺服”。节点图必须出现 `calibration_ui_node`、Orbbec、`image_proc`、xArm server、
`planner_node` 和 `move_service_node`。接口名从源码读取，至少列出
`/camera/color/image_rect_color`、`/xarm/xarm_states`、`/letbe/vision/annotated`、
`/letbe/planning_status`、`/letbe/execution_status` 和 `/letbe/move_once`。

- [ ] **Step 4: 把包内 README 缩成就近索引**

`src/letbe/README.md` 只保留：包职责、核心节点、launch 表、源码目录表、配置入口、
测试命令和指向根 `docs/` 的相对链接。删除硬编码工作空间路径和第二套完整操作教程。

- [ ] **Step 5: 检查入口文档链接和命令**

Run:

```bash
cd /home/lhy/xarm_ws
test -f docs/01-installation.md
test -f docs/02-architecture.md
rg -n 'roslaunch letbe calibration_ui.launch|http://localhost:8088/run.html' README.md
rg -n '/home/lhy/xarm_ws|src/Game|Re5|祖传' README.md docs/01-installation.md docs/02-architecture.md src/letbe/README.md
roslaunch --nodes letbe calibration_ui.launch
```

Expected: 主入口出现；历史/绝对路径扫描无结果；launch 能被解析并列出
`/calibration_ui_node`。

- [ ] **Step 6: 提交入口文档**

```bash
git add README.md docs/01-installation.md docs/02-architecture.md src/letbe/README.md
git commit -m "docs: add project entry and architecture"
```

---

### Task 3: 建立配置、标定和视觉权威文档

**Files:**

- Create: `docs/03-configuration.md`
- Create: `docs/04-calibration.md`
- Create: `docs/05-vision.md`
- Rewrite: `src/letbe/bd/README.md`

**Interfaces:**

- Consumes: `app.yaml`、`runtime_config.h/.cpp`、标定工具源码、视觉管线、现有 `bd` 文档
  中仍有效的现场经验。
- Produces: 设备参数、四组标定和视觉输出的单一权威说明。

- [ ] **Step 1: 写配置分组与生效规则**

`03-configuration.md` 按 `app.yaml` 的真实顺序解释以下分组：

```text
camera
robot
vision
strategy
required_strategy
advanced_strategy
yaw_continuity
j6_control
transfer_motion
path_optimization
calibration
execution
move_service
```

每组统一包含“作用、常改参数、默认安全值、修改后如何生效、错误值会怎样”。明确：

- 前端保存参数后，正在运行的节点不会热更新全部 ROS 参数，相关进程需要重启；
- 相机曝光/增益保存后需要重启相机；
- 页面 IP 用于启动同型号 xArm，不应写死到源码；
- `yaw_continuity.enabled` 与 `j6_control.continuity_enabled` 是不同层次；
- 关闭连续角不能关闭 J6 硬限保护；
- 公共标定系数只是示例基线。

- [ ] **Step 2: 合并四组标定流程**

`04-calibration.md` 固定结构：

```markdown
# 标定
## 为什么本项目采用固定拍照姿态
## 标定前必须固定的条件
## 前端标定入口
## 取料区 XY：像素到机器人平面
## 放置区 XY：托盘局部坐标到机器人平面
## 取料 Z 模型
## 放置 Z 模型
## affine、homography、plane、quadratic 的选择
## CSV 与运行目录
## 拟合结果如何写回 app.yaml
## 验收顺序与误差记录
## 什么时候必须重标
```

从现有 `bd` 文档迁移 rectified 输入、定格图片、正方形中心自动提取、手动点击备用、
小尖尖记录机器人坐标、九点放置标定、XY 与 Z 分离验证、训练/留一残差等有效内容。
raw 标定只作为“临时兼容路径”小节，不与 rectified 推荐流程并列。

- [ ] **Step 3: 写视觉输出、抓点和执行门槛**

`05-vision.md` 固定覆盖：

```markdown
# 视觉
## 输入和输出
## 预处理与轮廓
## 七类块和 2×3 内码
## HSV 顶面精修
## 顶面中心与视觉抓点
## stable 与 legacy 参考点模式
## yaw 定义
## 托盘 140 点定位
## 35 块执行门槛
## vision_debug 调参顺序
## 视觉能力边界
```

必须说明当前抓点定义为“顶面精修后由块类型/参考点模式计算的吸取像素”，不是轮廓
外接框中心的统一替代物；顶面精修失败且 `required=true` 时禁止执行。HSV 作为当前
工程的可选/受控顶面精修实现如实记录，不声称已经有未实现的无 HSV 分割方案。

- [ ] **Step 4: 把 bd README 缩成工具索引**

只列出：

```text
bd_csv_inspect
bd_pixel_picker
bd_square_center_extract
bd_xarm_get_pose_ros
bd_planar_fit
bd_height_fit
templates/
runtime/
```

每个条目说明输入、输出和是否可能控制机械臂；具体工作流链接到
`docs/04-calibration.md`，顶面说明链接到 `docs/05-vision.md`。

- [ ] **Step 5: 做配置与标定文档一致性检查**

Run:

```bash
cd /home/lhy/xarm_ws
for key in camera robot vision strategy required_strategy advanced_strategy yaw_continuity j6_control transfer_motion path_optimization calibration execution move_service; do
  rg -q "${key}" docs/03-configuration.md
done
rg -n 'pick_transform|place_transform|pick_z_model|place_z_model' docs/04-calibration.md
rg -n 'expected_total_targets|35|top_face_refine|stable|legacy' docs/05-vision.md
rg -n '/home/lhy/xarm_ws|src/Game|Re5|祖传' docs/03-configuration.md docs/04-calibration.md docs/05-vision.md src/letbe/bd/README.md
```

Expected: 必要概念全部存在；历史/绝对路径扫描无结果。

- [ ] **Step 6: 提交配置、标定和视觉文档**

```bash
git add docs/03-configuration.md docs/04-calibration.md docs/05-vision.md src/letbe/bd/README.md
git commit -m "docs: document configuration calibration and vision"
```

---

### Task 4: 记录策略、运动控制和 J6 的当前实现

**Files:**

- Create: `docs/06-strategy.md`
- Create: `docs/07-motion-and-j6.md`

**Interfaces:**

- Consumes: `strategy.cpp`、`target.cpp`、`planner_node.cpp`、`move_service_node.cpp`、
  `j6_run_search.cpp`、`j6_safety_planner.cpp`、`yaw_candidates.cpp`、
  `motion_sequence.cpp` 和相应测试。
- Produces: 策略纯算法边界、单步执行状态机和全轮 J6 安全行为的权威说明。

- [ ] **Step 1: 写必选、进阶和路径优化文档**

`06-strategy.md` 使用以下结构：

```markdown
# 策略与路径规划
## 策略输入和输出
## 为什么识别 35 块但执行 34 步
## 必选任务
## 进阶任务
## 放置参考点和方块姿态
## 路径优化 assignment_only
## 等价角如何保持语义
## 策略失败和回退
## 哪些参数只影响效率、不影响最终拼图
```

明确 `assignment_only` 不重排最终策略放置顺序，只从同色剩余实物块中选择代价最低
者。不要把开发过程中已删除的 `beam_search` 当成可用模式。

- [ ] **Step 2: 写抓放状态机和 J6 文档**

`07-motion-and-j6.md` 使用以下结构：

```markdown
# 运动控制与 J6
## planner_node 与 move_service_node 的职责
## 六个抓放关键位姿
## 到位反馈和失败停止
## TCP yaw 与实际 J6 的区别
## 方块语义等价角
## 连续角总开关
## 34 步全轮 J6 预检
## 自动解缠
## J6 规划边界与硬边界
## Cartesian 高位传送
## joint_ik 高位关节传送
## 控制开关和参数表
## 性能预期与实机验证
```

必须准确写明：

- 全轮搜索可以回溯修改早期候选，不是每步局部贪心；
- 预检成功后执行冻结的语义角、解缠和传送模式；
- 执行前仍读取新鲜反馈并检查硬限；
- 关闭连续角时自动解缠关闭，但硬限保护仍开启；
- 解缠只允许未吸取且处于安全高度；
- `joint_ik` 同时规划六关节，可把 J6 转角合并进高位平移，但性能收益只能实测；
- `fallback_before_pick`、`preflight_enabled`、速度、加速度、超时和最大关节跳变均可配置；
- 自动测试不等价于 34 步带载、线缆和碰撞验收。

- [ ] **Step 3: 用源码与测试名称校验关键声明**

Run:

```bash
cd /home/lhy/xarm_ws
rg -n 'assignment_only|precomputed_color_diversity|row_fullness' src/letbe/src src/letbe/config/app.yaml
rg -n 'CapturedLateDeadEndCanReviseEarlierChoice|ContinuityMasterSwitchKeepsHardLimitProtection|FrozenPathValidation' src/letbe/test
rg -n '全轮|冻结|硬限|joint_ik|fallback_before_pick|preflight_enabled' docs/07-motion-and-j6.md
rg -n '/home/lhy/xarm_ws|src/Game|Re5|祖传' docs/06-strategy.md docs/07-motion-and-j6.md
```

Expected: 每项说明有当前实现或测试依据；历史/绝对路径扫描无结果。

- [ ] **Step 4: 提交策略和控制文档**

```bash
git add docs/06-strategy.md docs/07-motion-and-j6.md
git commit -m "docs: document strategy motion and j6"
```

---

### Task 5: 建立统一前端操作、安全和现象式排障文档

**Files:**

- Create: `docs/08-operation.md`
- Create: `docs/09-safety.md`
- Create: `docs/10-troubleshooting.md`

**Interfaces:**

- Consumes: `calibration_ui.launch`、`run.html`、`run.js`、UI API、运行状态消息、当前
  planner/move-service 日志语义。
- Produces: 普通使用者从一条命令到必选/进阶执行的完整路径，以及不会绕过安全门槛的
  故障处理流程。

- [ ] **Step 1: 写一个前端入口的完整操作文档**

`08-operation.md` 固定顺序：

```markdown
# 使用统一前端运行
## 启动命令和页面地址
## 页面能管理哪些进程
## 第一次运行前检查
## 启动相机
## 启动 rectified 图
## 输入 IP 并启动 xArm
## 回到固定拍照姿态
## dry-run 验证
## 执行必选任务
## 执行进阶任务
## 视觉确认窗口
## 规划和执行状态
## 正常停止与异常停止
## 哪些改动需要重启
```

同时说明标定页 `http://localhost:8088/` 与运行页 `/run.html` 的职责。任何“点击运行”
步骤前必须先确认图像、xArm 状态、新鲜反馈、标定和 `dry_run` 状态。

- [ ] **Step 2: 写独立安全文档**

`09-safety.md` 固定包含：

- 软件测试不能证明物理安全；
- 急停可达、工作区清空、线缆余量、末端负载和吸盘 IO 检查；
- 第二台同型号 xArm 必须重新确认 IP、TCP、安装、标定和服务命名空间；
- dry-run → 空载低速 → 短子集 → 完整空载 → 带载完整轮的速度阶梯；
- J6 `planning_limit_deg` 与 `hard_limit_deg` 的区别；
- 不得通过关闭安全、跳过反馈或关闭控制器检查来绕过失败；
- `transfer_motion.preflight_enabled=false` 不作为公共推荐；
- 操作者如何安全停止页面子进程和 ROS 节点。

- [ ] **Step 3: 写按现象组织的排障表**

`10-troubleshooting.md` 每项使用固定模板：

```markdown
## [现象]
**首先检查：**
**页面或命令：**
**常见原因：**
**处理：**
**不要这样做：**
```

必须覆盖：前端打不开、IP 连接失败、没有 rectified 图、识别不是 35、按 Enter 后
不动、J6 预检失败、解缠触发/失败、接近硬限、`joint_ik` 未提速、XY 准但 Z 错、
保存配置后未生效。对“按 Enter 后不动”明确先看 `/letbe/planning_status` 和日志中的
preflight/gate 错误，不把失败归结为单一原因。

- [ ] **Step 4: 校验前端字段、状态和排障命令**

Run:

```bash
cd /home/lhy/xarm_ws
rg -n 'api/process/(camera|rectified|xarm|runtime)|run.html|continuity' src/letbe/src/calibration_ui_node.cpp src/letbe/web/calibration_ui/run.js
rg -n 'roslaunch letbe calibration_ui.launch|localhost:8088/run.html' docs/08-operation.md
rg -n 'dry-run|急停|hard_limit_deg|preflight_enabled' docs/09-safety.md
rg -n '按 Enter|preflight|joint_ik|rectified|35' docs/10-troubleshooting.md
rg -n '/home/lhy/xarm_ws|src/Game|Re5|祖传' docs/08-operation.md docs/09-safety.md docs/10-troubleshooting.md
```

Expected: 主流程和关键故障全部可检索；历史/绝对路径扫描无结果。

- [ ] **Step 5: 提交操作、安全和排障文档**

```bash
git add docs/08-operation.md docs/09-safety.md docs/10-troubleshooting.md
git commit -m "docs: add frontend operation and troubleshooting"
```

---

### Task 6: 建立测试、开发工具和输出目录说明

**Files:**

- Create: `docs/11-testing.md`
- Create: `docs/development-tools.md`
- Rewrite: `src/letbe/speed_report/README.md`
- Rewrite: `src/letbe/vision_report/README.md`
- Rewrite: `src/letbe/vision_report_images/README.md`

**Interfaces:**

- Consumes: 当前 CMake 测试注册、独立公开克隆结果、视觉报告和速度实验节点/launch。
- Produces: 一份持续更新的测试真相和不干扰主流程的开发工具索引。

- [ ] **Step 1: 写持续更新的测试文档**

`11-testing.md` 不按提交日期堆叠，使用：

```markdown
# 构建、自动测试与实机验收
## 自动测试能证明什么
## 自动测试不能证明什么
## 干净环境构建
## 完整测试命令
## 当前验证结果
## JavaScript 语法检查
## 子模块完整性检查
## 无硬件测试原则
## 实机验收清单
```

当前结果写为“独立递归克隆提交 `d169259` 时为 476 项、0 错误、0 失败；文档重构
最终提交还将重新生成最新数字”。最终验证后把提交和数量更新为实际输出，不复制旧的
392/430 等阶段性数字。

- [ ] **Step 2: 写开发工具导航**

`development-tools.md` 分三类：

- 标定工具：链接到 `src/letbe/bd/README.md`；
- 视觉报告：说明纯视觉、不控制机械臂，链接本地工具 README；
- 速度实验：区分纯静态角度实验和真实运动耗时实验，给出醒目的运动警告。

- [ ] **Step 3: 精简工具本地 README**

`speed_report/README.md` 只保留现有两类实验的 launch 参数、输出 CSV 字段和物理风险；
所有输出目录改成参数化示例或 `/tmp`，不出现 `/home/lhy/xarm_ws`。不得再用“旧路径”
描述 `legacy`，改为“基准路径模式”。

`vision_report/README.md` 只保留窗口按键、输出文件、CSV/图片含义和输出目录覆盖参数；
删除重复的编译、相机和 rectified 主流程，改为链接根文档。

`vision_report_images/README.md` 说明这是 `vision_debug` 的可忽略运行输出目录，默认
产物不入 Git，正式测试素材位于 `test/fixtures`。

- [ ] **Step 4: 检查测试数字和工具安全表述**

Run:

```bash
cd /home/lhy/xarm_ws
rg -n '476 tests|0 errors|0 failures|实机' docs/11-testing.md
rg -n '不控制机械臂|真实运动|急停' docs/development-tools.md src/letbe/speed_report/README.md src/letbe/vision_report/README.md
rg -n '/home/lhy/xarm_ws|392 tests|430 tests|旧路径' docs/11-testing.md docs/development-tools.md src/letbe/speed_report/README.md src/letbe/vision_report/README.md src/letbe/vision_report_images/README.md
```

Expected: 只有当前验证数字；危险工具明确标注；历史/绝对路径扫描无结果。

- [ ] **Step 5: 提交测试和工具文档**

```bash
git add docs/11-testing.md docs/development-tools.md \
  src/letbe/speed_report/README.md src/letbe/vision_report/README.md \
  src/letbe/vision_report_images/README.md
git commit -m "docs: document testing and development tools"
```

---

### Task 7: 删除已迁移的重复和历史文档

**Files:**

- Delete: 本计划“Delete after migration”中的全部文件和目录。
- Modify: `.gitignore`

**Interfaces:**

- Consumes: Tasks 2–6 已落地且链接有效的新文档。
- Produces: 当前公开树只包含现行工程文档；历史内容仍在 Git 历史中。

- [ ] **Step 1: 逐项确认旧文档的有效主题已有新归属**

Run:

```bash
cd /home/lhy/xarm_ws
rg -n '^#|^##' src/letbe/COMMON_COMMANDS.md src/letbe/DEBUG_COMMANDS.md src/letbe/bd/*.md
rg -n '相机|rectified|标定|顶面|参考点|必选|调试|正式运行' docs/*.md
```

Expected: 每个仍有价值的旧主题能在 `docs/*.md` 找到明确归属；缺项先补新文档再删除。

- [ ] **Step 2: 删除重复操作文档、开发过程和按日期验证报告**

使用 `apply_patch` 删除：

```text
src/letbe/COMMON_COMMANDS.md
src/letbe/DEBUG_COMMANDS.md
src/letbe/bd/CAMERA_RECTIFIED_SETUP.md
src/letbe/bd/HIGH_PRECISION_RECTIFIED_CALIBRATION.md
src/letbe/bd/RAW_IMAGE_CALIBRATION.md
src/letbe/bd/REQUIRED_COLOR_DIVERSITY_PLAN.md
src/letbe/bd/STABLE_REFERENCE_POINTS.md
src/letbe/bd/TOP_FACE_CENTER_DEBUG.md
docs/superpowers/**
src/docs/superpowers/**
docs/verification/**
```

这会删除本设计和实施计划的当前树副本；提交历史继续保留它们。

- [ ] **Step 3: 更新 ignore 规则以阻止过程文档重新进入公开树**

`.gitignore` 统一增加：

```gitignore
/docs/superpowers/
/src/docs/superpowers/
```

保留现有 `.superpowers/`、工作树、构建目录、标定 runtime、报告 assets 和图片输出
规则。不要忽略正式 `docs/*.md`。

- [ ] **Step 4: 检查正式树没有历史导航和断链**

Run:

```bash
cd /home/lhy/xarm_ws
test ! -e docs/superpowers
test ! -e src/docs/superpowers
test ! -e docs/verification
test ! -e src/letbe/COMMON_COMMANDS.md
test ! -e src/letbe/DEBUG_COMMANDS.md
rg -n 'docs/superpowers|src/docs/superpowers|docs/verification|COMMON_COMMANDS|DEBUG_COMMANDS' README.md docs src/letbe --glob '*.md'
git diff --check
```

Expected: 所有 `test ! -e` 成功，`rg` 无结果，`git diff --check` 无错误。

- [ ] **Step 5: 提交历史清理**

```bash
git add -A .gitignore docs src/docs src/letbe
git commit -m "docs: remove historical development records"
```

---

### Task 8: 完整验证、独立克隆和最终文档校正

**Files:**

- Modify if evidence changes: `docs/11-testing.md`
- Modify if broken links or mismatches are found: corresponding current Markdown/config files only.

**Interfaces:**

- Consumes: Tasks 1–7 的完整公开树。
- Produces: 可推送的、从独立克隆验证过的公开仓库状态。

- [ ] **Step 1: 检查工作树和用户配置隔离**

Run:

```bash
cd /home/lhy/xarm_ws
git status --short
git -C /home/lhy/xarm_ws/.worktrees/j6-joint-transfer status --short --branch
```

Expected: 主工作树只含本任务预期修改或干净；功能工作树仍只保留用户自己的
`src/letbe/config/app.yaml` 修改。

- [ ] **Step 2: 完整构建和自动测试**

Run:

```bash
cd /home/lhy/xarm_ws
env -u CMAKE_PREFIX_PATH \
    -u LD_LIBRARY_PATH \
    -u ROS_PACKAGE_PATH \
    -u PKG_CONFIG_PATH \
    -u PYTHONPATH \
    -u ROSLISP_PACKAGE_DIRECTORIES \
    -u LUA_PATH \
    -u LUA_CPATH \
    bash --noprofile --norc -c '
      source /opt/ros/noetic/setup.bash
      catkin_make -DCATKIN_ENABLE_TESTING=ON -j2
      source devel/setup.bash
      catkin_make run_tests -j2
      catkin_test_results build/test_results
    '
```

Expected: 构建成功，0 errors、0 failures。把实际测试总数和当前根提交前缀写入
`docs/11-testing.md`；不能继续硬编码 476，如果新增契约测试改变了总数。

- [ ] **Step 3: 检查前端脚本和主 launch**

Run:

```bash
cd /home/lhy/xarm_ws
node --check src/letbe/web/calibration_ui/app.js
node --check src/letbe/web/calibration_ui/run.js
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch --nodes letbe calibration_ui.launch
```

Expected: 两个 JavaScript 文件状态 0；launch 列出 `/calibration_ui_node`。

- [ ] **Step 4: 检查 Markdown 链接和公开措辞**

使用下面的 Python 标准库脚本扫描所有受 Git 跟踪的 Markdown：跳过 `http://`、
`https://`、绝对路径和纯锚点，只验证非代码块中的相对文件链接是否存在：

```bash
cd /home/lhy/xarm_ws
python3 - <<'PY'
import pathlib
import re
import subprocess
import sys

root = pathlib.Path.cwd()
tracked = subprocess.run(
    ["git", "ls-files", "*.md"],
    check=True,
    text=True,
    capture_output=True,
).stdout.splitlines()
link_pattern = re.compile(r"(?<!!)\[[^\]]+\]\(([^)]+)\)")
errors = []
for relative in tracked:
    source_path = root / relative
    in_fence = False
    for line_number, line in enumerate(
        source_path.read_text(encoding="utf-8").splitlines(), start=1
    ):
        if line.lstrip().startswith("```"):
            in_fence = not in_fence
            continue
        if in_fence:
            continue
        for raw_target in link_pattern.findall(line):
            target = raw_target.strip().split("#", 1)[0]
            if (
                not target
                or target.startswith(("http://", "https://", "mailto:", "/"))
            ):
                continue
            decoded = target.replace("%20", " ")
            resolved = (source_path.parent / decoded).resolve()
            if not resolved.exists():
                errors.append(f"{relative}:{line_number}: {raw_target}")
if errors:
    print("\n".join(errors))
    sys.exit(1)
print(f"checked {len(tracked)} tracked Markdown files")
PY
```

Expected: 输出受跟踪 Markdown 数量，状态为 0。随后运行公开措辞扫描：

```bash
cd /home/lhy/xarm_ws
rg -n '/home/lhy/xarm_ws|src/Game|Re5|祖传|本次优化|此前版本|历史实现' \
  README.md docs src/letbe \
  --glob '*.md' --glob '*.yaml' --glob '*.cpp'
rg -n 'maintainer@example.com|本仓库暂不提供项目级开源许可证' README.md src/letbe/package.xml
git diff --check
git submodule status --recursive
```

Expected: 第一、第二个 `rg` 无结果；diff 无空白错误；三个子模块均无 `-`、`+` 或
`U` 前缀。

- [ ] **Step 5: 从独立递归克隆验证公开组成**

先提交 Task 8 前面产生的测试数字或链接修正，然后创建明确的临时目录：

```bash
audit_dir=$(mktemp -d /tmp/xarm-public-docs-audit.XXXXXX)
git clone --recurse-submodules /home/lhy/xarm_ws "${audit_dir}/repo"
cd "${audit_dir}/repo"
git submodule status --recursive
source /opt/ros/noetic/setup.bash
catkin_make -DCATKIN_ENABLE_TESTING=ON -j2
catkin_make run_tests -j2
catkin_test_results build/test_results
```

Expected: 独立副本构建成功，测试数字与 `docs/11-testing.md` 一致。临时目录仅用于
审计；不要对不明确路径执行递归删除。

- [ ] **Step 6: 提交最终证据校正**

```bash
git add README.md docs src/letbe .gitignore LICENSE
git commit -m "docs: finalize public repository guide"
```

如果 Step 2 之后没有任何文件变化，则不创建空提交，直接记录现有 HEAD 和验证输出。

- [ ] **Step 7: 最终状态检查**

Run:

```bash
cd /home/lhy/xarm_ws
git status --short --branch
git log --oneline -8
```

Expected: 主工作树干净；最近提交按公共契约、入口、专题文档、历史清理和最终校正分层。
