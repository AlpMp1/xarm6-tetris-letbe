# IK 分支普适性与执行授权 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 跳过越过有效 J6 边界的 IK 腕部分支，并在连续角或高位 `joint_ik` 开启时通过前端一次性授权后才执行冻结计划，同时提供独立回零按钮。

**Architecture:** 通用腕部分支解析器接受候选校验回调，规划器注入与现有 J6 配置一致的有效边界。新增纯 C++ 一次性执行授权门，规划器通过 `std_srvs/Trigger` 暴露授权服务；正式运行前端只转发服务并根据规划状态控制按钮。前端任务启动显式跳过隐式回零，两个任务卡片共用安全的后端回零接口。

**Tech Stack:** C++17、ROS1 Noetic、Catkin、`std_srvs/Trigger`、xArm ROS 服务、原生 HTML/CSS/JavaScript、GoogleTest。

## Global Constraints

- 不扩大或绕过 `j6_control.hard_limit_deg`，不放宽 J1–J5 的 `max_joint_jump_deg`。
- 不改变方块 yaw、形状等价角定义、候选优先级或接触区运动原语。
- 只有连续角开启，或高位转运开启且模式为 `joint_ik` 时，才要求人工“开始执行”。
- 两项都关闭时，预检成功后自动执行。
- 前端任务启动不再隐式回零；命令行直接启动的默认回零行为保持不变。
- 授权只对当前已经冻结的计划生效，不能提前、重复或跨轮使用。
- 不提交、不覆盖 `src/letbe/config/app.yaml` 的操作者修改。
- 真机运动不由自动化测试触发；最终只提供空载验证步骤。

---

### Task 1: 让腕部分支搜索跳过 J6 越界候选

**Files:**
- Modify: `src/letbe/include/letbe/wrist_branch_continuity.h`
- Modify: `src/letbe/src/wrist_branch_continuity.cpp`
- Modify: `src/letbe/src/planner_node.cpp`
- Test: `src/letbe/test/test_wrist_branch_continuity.cpp`

**Interfaces:**
- Consumes: `EffectiveJ6PlanningLimitRad(const J6ControlConfig&)`。
- Produces: `JointCandidateValidator`，签名为 `std::function<bool(const Joint6&, std::string*)>`；`ResolveContinuousWristBranch` 新增最后一个可选参数 `const JointCandidateValidator& validate_candidate = JointCandidateValidator{}`。

- [ ] **Step 1: 写出捕获 183.5°模式的失败测试**

在 `test_wrist_branch_continuity.cpp` 增加两个测试。第一个让原始分支因 J4 跳变进入重试，第一次重试的 J1–J5 连续但 J6=183.5°，第二次重试安全；第二个让所有重试都越界：

```cpp
TEST(WristBranchContinuityTest,
     SkipsContinuousRetryOutsideJ6BoundaryAndUsesNextSafeBranch) {
  letbe::Joint6 previous{};
  previous[5] = Deg(32.0);
  letbe::Joint6 raw = previous;
  raw[3] = Deg(-179.0);
  letbe::Joint6 outside = previous;
  outside[5] = Deg(-176.5);  // UnwrapNear(32°, -176.5°) == 183.5°.
  letbe::Joint6 safe = previous;
  safe[5] = Deg(3.0);
  int retries = 0;

  const auto result = letbe::ResolveContinuousWristBranch(
      previous, raw, letbe::Pose6{}, Deg(120.0), 4,
      [&] {
        ++retries;
        return letbe::InverseJointCheck{
            true, retries == 1 ? outside : safe, "IK solved"};
      },
      [](const letbe::Joint6&) {
        return letbe::ForwardPoseCheck{true, letbe::Pose6{}, "FK matched"};
      },
      [](const letbe::Joint6& candidate, std::string* reason) {
        if (std::abs(candidate[5]) >= Deg(180.0)) {
          *reason = "candidate reaches J6 boundary";
          return false;
        }
        return true;
      });

  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(2, retries);
  EXPECT_NEAR(Deg(3.0), result.joints[5], 1e-9);
}

TEST(WristBranchContinuityTest, ReportsBoundaryAfterAllRetriesAreUnsafe) {
  letbe::Joint6 previous{};
  previous[5] = Deg(32.0);
  letbe::Joint6 raw = previous;
  raw[3] = Deg(-179.0);
  letbe::Joint6 outside = previous;
  outside[5] = Deg(-176.5);
  int retries = 0;
  int fk_calls = 0;

  const auto result = letbe::ResolveContinuousWristBranch(
      previous, raw, letbe::Pose6{}, Deg(120.0), 3,
      [&] {
        ++retries;
        return letbe::InverseJointCheck{true, outside, "IK solved"};
      },
      [&](const letbe::Joint6&) {
        ++fk_calls;
        return letbe::ForwardPoseCheck{true, letbe::Pose6{}, "FK matched"};
      },
      [](const letbe::Joint6& candidate, std::string* reason) {
        if (std::abs(candidate[5]) >= Deg(180.0)) {
          *reason = "candidate reaches J6 boundary";
          return false;
        }
        return true;
      });

  EXPECT_FALSE(result.ok);
  EXPECT_EQ(2, retries);
  EXPECT_EQ(0, fk_calls);
  EXPECT_NE(std::string::npos, result.reason.find("J6 boundary"));
}
```

- [ ] **Step 2: 运行测试并确认真实 RED**

Run:

```bash
catkin_make tests
source devel/setup.bash
devel/lib/letbe/test_wrist_branch_continuity
```

Expected: 编译失败，提示 `ResolveContinuousWristBranch` 不接受候选校验参数。

- [ ] **Step 3: 实现最小候选校验机制**

在头文件声明：

```cpp
using JointCandidateValidator =
    std::function<bool(const Joint6& joints, std::string* reason)>;

WristBranchResult ResolveContinuousWristBranch(
    const Joint6& previous_joints, const Joint6& raw_joints,
    const Pose6& target_pose, double max_joint_jump_rad,
    std::size_t max_ik_attempts, const InverseJointSolver& retry_ik,
    const ForwardPoseSolver& solve_fk,
    const JointCandidateValidator& validate_candidate =
        JointCandidateValidator{});
```

在实现中为原始候选和每个重试候选依次执行 `IsContinuous` 与校验回调。校验拒绝时保存原因并继续重试；重试候选只有校验通过后才调用 FK。不得在第一个越界候选处返回。

在 `PlannerNode::ResolveIkForPath` 注入边界校验：先检查硬限位，再检查
`EffectiveJ6PlanningLimitRad`。连续角关闭时有效边界等于硬限位；开启时保留软走廊。

```cpp
[this](const Joint6& candidate, std::string* reason) {
  const double center = DegreesToRadians(config_.j6_control.center_deg);
  const double hard = DegreesToRadians(config_.j6_control.hard_limit_deg);
  const double effective = EffectiveJ6PlanningLimitRad(config_.j6_control);
  const double distance = std::abs(candidate[5] - center);
  if (distance >= hard) {
    *reason = "IK branch reaches the hard J6 limit";
    return false;
  }
  if (config_.j6_control.safety_enabled && distance >= effective) {
    *reason = "IK branch leaves the J6 planning corridor";
    return false;
  }
  return true;
}
```

- [ ] **Step 4: 运行聚焦回归测试**

Run:

```bash
catkin_make tests
source devel/setup.bash
devel/lib/letbe/test_wrist_branch_continuity
devel/lib/letbe/test_adaptive_j6_path
devel/lib/letbe/test_j6_safety_planner
```

Expected: 全部 PASS；新测试证明越界分支不会让搜索过早终止。

- [ ] **Step 5: 提交 Task 1**

```bash
git add src/letbe/include/letbe/wrist_branch_continuity.h \
        src/letbe/src/wrist_branch_continuity.cpp \
        src/letbe/src/planner_node.cpp \
        src/letbe/test/test_wrist_branch_continuity.cpp
git commit -m "fix: continue past unsafe wrist IK branches"
```

---

### Task 2: 建立一次性执行授权门

**Files:**
- Create: `src/letbe/include/letbe/execution_approval_gate.h`
- Create: `src/letbe/src/execution_approval_gate.cpp`
- Create: `src/letbe/test/test_execution_approval_gate.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: `J6ControlConfig`、`TransferMotionConfig`。
- Produces:
  - `bool ManualExecutionApprovalRequired(bool dry_run, const J6ControlConfig&, const TransferMotionConfig&)`；
  - `ExecutionApprovalGate::Begin(bool required)`；
  - `ExecutionApprovalGate::MarkPreflightComplete()`；
  - `ExecutionApprovalGate::TryAuthorize()`；
  - `ExecutionApprovalGate::awaiting()`、`authorized()`、`ConsumeReady()`。

- [ ] **Step 1: 写授权规则和状态机失败测试**

测试必须覆盖四类行为：连续角单独开启需授权、`joint_ik` 单独开启需授权、两者关闭自动执行、授权只能在预检完成后接受且只能消费一次。

```cpp
TEST(ExecutionApprovalGateTest, JointTransferAloneRequiresApproval) {
  letbe::J6ControlConfig j6;
  j6.continuity_enabled = false;
  letbe::TransferMotionConfig transfer;
  transfer.enabled = true;
  transfer.mode = "joint_ik";
  EXPECT_TRUE(letbe::ManualExecutionApprovalRequired(false, j6, transfer));
}

TEST(ExecutionApprovalGateTest, AuthorizationIsCurrentRunAndOneShot) {
  letbe::ExecutionApprovalGate gate;
  gate.Begin(true);
  EXPECT_FALSE(gate.TryAuthorize().accepted);
  gate.MarkPreflightComplete();
  EXPECT_TRUE(gate.awaiting());
  EXPECT_TRUE(gate.TryAuthorize().accepted);
  EXPECT_TRUE(gate.authorized());
  EXPECT_TRUE(gate.ConsumeReady());
  EXPECT_FALSE(gate.ConsumeReady());
  EXPECT_FALSE(gate.TryAuthorize().accepted);
}
```

- [ ] **Step 2: 运行并确认 RED**

Run: `catkin_make tests`

Expected: 编译失败，提示 `execution_approval_gate.h` 不存在。

- [ ] **Step 3: 实现线程安全的最小状态机**

使用内部 `std::mutex` 保护以下状态：`kPlanning`、`kAutomaticReady`、`kAwaiting`、
`kAuthorized`、`kConsumed`。`TryAuthorize` 返回：

```cpp
struct ExecutionApprovalResult {
  bool accepted = false;
  std::string message;
};
```

`MarkPreflightComplete` 根据 `Begin(required)` 进入 `kAwaiting` 或 `kAutomaticReady`；
`ConsumeReady` 只允许 `kAutomaticReady` 或 `kAuthorized` 各消费一次。`dry_run=true` 时
`ManualExecutionApprovalRequired` 必须返回 false。

将新源文件加入 `letbe_core`，新增 `catkin_add_gtest(test_execution_approval_gate ...)` 并链接
`letbe_core`。

- [ ] **Step 4: 运行聚焦测试**

Run:

```bash
catkin_make tests
source devel/setup.bash
devel/lib/letbe/test_execution_approval_gate
```

Expected: 全部 PASS。

- [ ] **Step 5: 提交 Task 2**

```bash
git add src/letbe/include/letbe/execution_approval_gate.h \
        src/letbe/src/execution_approval_gate.cpp \
        src/letbe/test/test_execution_approval_gate.cpp \
        src/letbe/CMakeLists.txt
git commit -m "feat: add one-shot execution approval gate"
```

---

### Task 3: 将授权门接入规划器 ROS 流程

**Files:**
- Modify: `src/letbe/src/planner_node.cpp`
- Modify: `src/letbe/CMakeLists.txt`
- Modify: `src/letbe/package.xml`
- Test: `src/letbe/test/test_execution_approval_gate.cpp`
- Test: `src/letbe/test/test_calibration_ui_j6_controls.cpp`

**Interfaces:**
- Consumes: Task 2 的 `ExecutionApprovalGate`。
- Produces: `/letbe/authorize_execution` (`std_srvs/Trigger`)；规划状态
  `segment="awaiting_execution"` 和 `segment="execution_authorized"`。

- [ ] **Step 1: 先扩展失败测试中的接口契约**

在授权门测试加入 `Begin(false) -> MarkPreflightComplete() -> ConsumeReady()==true`，并确认
不接受手动授权。在 UI/源码契约测试中先断言以下字符串存在：

```cpp
ExpectContains(source, "/letbe/authorize_execution");
ExpectContains(source, "awaiting_execution");
ExpectContains(source, "std_srvs::Trigger");
```

- [ ] **Step 2: 运行并确认 RED**

Run:

```bash
catkin_make tests
source devel/setup.bash
devel/lib/letbe/test_execution_approval_gate
devel/lib/letbe/test_calibration_ui_j6_controls
```

Expected: 授权门自动模式断言或源码契约断言失败。

- [ ] **Step 3: 增加 ROS 依赖和授权服务**

在 Catkin 组件、`catkin_package` 与 `package.xml` 中加入 `std_srvs`。规划器初始化时发布：

```cpp
authorize_execution_server_ = nh_.advertiseService(
    "/letbe/authorize_execution",
    &PlannerNode::AuthorizeExecution, this);
```

服务回调调用 `approval_gate_.TryAuthorize()`，把结果写入 Trigger response；接受时调用
`approval_ready_.notify_all()`。提前点击、重复点击均由状态机返回失败原因。

- [ ] **Step 4: 在预检成功与运动执行之间等待授权**

每次正式预检开始前调用：

```cpp
approval_gate_.Begin(ManualExecutionApprovalRequired(
    config_.execution.dry_run, config_.j6_control,
    config_.transfer_motion));
```

`PublishPreflightSuccess(frozen)` 后调用 `MarkPreflightComplete()`。如果 `awaiting()`：

1. 发布 `awaiting_execution`，消息为“整轮预检完成，等待点击开始执行”；
2. 在条件变量上等待 `authorized()` 或 `!ros::ok()`；
3. 用 `ValidatePlanningState(ReadState())` 再检查反馈；
4. `ConsumeReady()` 成功后发布 `execution_authorized` 并进入原执行循环。

自动模式直接 `ConsumeReady()` 后执行。预检失败、进程停止或反馈失效不得进入执行循环。

- [ ] **Step 5: 构建实际规划器并运行聚焦测试**

Run:

```bash
catkin_make
catkin_make tests
source devel/setup.bash
devel/lib/letbe/test_execution_approval_gate
devel/lib/letbe/test_calibration_ui_j6_controls
```

Expected: `planner_node` 链接成功，所有聚焦测试 PASS。

- [ ] **Step 6: 提交 Task 3**

```bash
git add src/letbe/src/planner_node.cpp src/letbe/CMakeLists.txt \
        src/letbe/package.xml \
        src/letbe/test/test_execution_approval_gate.cpp \
        src/letbe/test/test_calibration_ui_j6_controls.cpp
git commit -m "feat: wait for explicit execution approval"
```

---

### Task 4: 增加后端授权、回零接口和前端启动覆盖

**Files:**
- Modify: `src/letbe/src/calibration_ui_node.cpp`
- Modify: `src/letbe/launch/full_system.launch`
- Test: `src/letbe/test/test_calibration_ui_j6_controls.cpp`
- Test: `src/letbe/test/test_calibration_ui_workspace_inheritance.cpp`

**Interfaces:**
- Consumes: `/letbe/authorize_execution`、配置中的 `/xarm/go_home`。
- Produces: `POST /api/run/execute`、`POST /api/robot/go-home`、launch 参数
  `go_home_before_vision`。

- [ ] **Step 1: 写后端和 launch 契约失败测试**

在 UI 契约测试读取 `calibration_ui_node.cpp` 与 `full_system.launch`，断言：

```cpp
ExpectContains(source, "/api/run/execute");
ExpectContains(source, "/api/robot/go-home");
ExpectContains(source, "/letbe/authorize_execution");
ExpectContains(source, "go_home_before_vision:=false");
ExpectContains(launch, "<arg name=\"go_home_before_vision\" default=\"true\"/>");
ExpectContains(launch,
               "execution/go_home_before_vision\" value=\"$(arg go_home_before_vision)");
```

- [ ] **Step 2: 运行契约测试并确认 RED**

Run:

```bash
catkin_make tests
source devel/setup.bash
devel/lib/letbe/test_calibration_ui_j6_controls
devel/lib/letbe/test_calibration_ui_workspace_inheritance
```

Expected: 缺少路由和 launch 参数的断言失败。

- [ ] **Step 3: 实现 `/api/run/execute`**

`CalibrationUiNode` 新增 `std_srvs::Trigger` client。HTTP handler 先检查 runtime PID 存活，
等待授权服务短暂出现，然后调用服务；ROS response `success=false` 时返回 HTTP 409 和原始
message，成功时记录日志并返回 JSON。浏览器状态不作为授权依据。

- [ ] **Step 4: 实现安全回零 HTTP 接口**

新增配置服务 client `go_home_client_`。`POST /api/robot/go-home` 必须在后端依次检查：

1. 当前没有正式 runtime；
2. xArm 连接状态为 ready；
3. 通过已有 `ExecutePreparedXArmMove` 执行 clear error、enable、mode 0、state 0；
4. 调用配置的 `go_home_service`，速度/加速度/时间使用 `go_home_mvvelo`、
   `go_home_mvacc`、`go_home_mvtime`；
5. xArm 返回值非零时返回失败，不自动启动任务。

- [ ] **Step 5: 让前端启动任务跳过隐式回零**

在 `full_system.launch` 增加默认 `true` 的 `go_home_before_vision` 参数并覆盖规划器私有参数。
UI 生成的必选、进阶和视觉预检命令追加：

```text
go_home_before_vision:=false
```

这样页面入口直接去 `standby_pose`；命令行未传参数时仍保持自动回零。

- [ ] **Step 6: 构建后端并运行契约测试**

Run:

```bash
catkin_make
catkin_make tests
source devel/setup.bash
devel/lib/letbe/test_calibration_ui_j6_controls
devel/lib/letbe/test_calibration_ui_workspace_inheritance
```

Expected: `calibration_ui_node` 链接成功，契约测试 PASS。

- [ ] **Step 7: 提交 Task 4**

```bash
git add src/letbe/src/calibration_ui_node.cpp \
        src/letbe/launch/full_system.launch \
        src/letbe/test/test_calibration_ui_j6_controls.cpp \
        src/letbe/test/test_calibration_ui_workspace_inheritance.cpp
git commit -m "feat: expose execution and home controls"
```

---

### Task 5: 增加正式运行页面按钮和状态映射

**Files:**
- Modify: `src/letbe/web/calibration_ui/run.html`
- Modify: `src/letbe/web/calibration_ui/run.js`
- Modify: `src/letbe/web/calibration_ui/styles.css`
- Test: `src/letbe/test/test_calibration_ui_j6_controls.cpp`

**Interfaces:**
- Consumes: `/api/run/execute`、`/api/robot/go-home`、状态 segment
  `awaiting_execution`、现有运行参数 DOM。
- Produces: `#authorizeExecution`、`#homeRequired`、`#homeAdvanced`。

- [ ] **Step 1: 写页面按钮与状态契约失败测试**

```cpp
ExpectContains(html, "id=\"authorizeExecution\"");
ExpectContains(html, "id=\"homeRequired\"");
ExpectContains(html, "id=\"homeAdvanced\"");
ExpectContains(script, "awaiting_execution");
ExpectContains(script, "/api/run/execute");
ExpectContains(script, "/api/robot/go-home");
ExpectContains(script, "当前模式预检后自动执行");
ExpectContains(script, "预检失败，不能执行");
```

- [ ] **Step 2: 运行并确认 RED**

Run:

```bash
catkin_make tests
source devel/setup.bash
devel/lib/letbe/test_calibration_ui_j6_controls
```

Expected: 缺少按钮和状态字符串的断言失败。

- [ ] **Step 3: 修改页面布局**

在 J6 状态网格下增加全宽主按钮 `authorizeExecution`。必选和进阶卡片底部各改成
`.button-row task-actions`，包含一个回零按钮和原任务按钮。CSS 让两个按钮等宽且窄屏换行，
不新增独立页面或弹窗。

- [ ] **Step 4: 实现开始执行状态映射**

新增 `manualApprovalConfigured()`，规则必须与 C++ 一致：

```js
function manualApprovalConfigured() {
  const continuity = fieldInput("j6_control/continuity_enabled");
  const transfer = fieldInput("transfer_motion/enabled");
  const mode = fieldInput("transfer_motion/mode");
  return !!(continuity && continuity.checked)
    || !!(transfer && transfer.checked && mode && mode.value === "joint_ik");
}
```

`updateExecutionApprovalButton()` 按顺序处理：无增强模式、runtime 未运行、
`preflight_failed`、`awaiting_execution`、预检中、已授权/执行中。只有
`awaiting_execution` 设置 `disabled=false`。按钮点击调用 `/api/run/execute`，请求发出后立即
禁用，下一次轮询决定最终状态。

- [ ] **Step 5: 绑定两个回零按钮并同步禁用条件**

两个按钮调用同一个函数 `requestGoHome()`，POST `/api/robot/go-home`。当 runtime 运行、
xArm 非 ready 或正在提交时禁用。正式运行按钮仍受原安全监控与 runtime 条件控制。

- [ ] **Step 6: 运行页面契约和完整 UI 后端构建**

Run:

```bash
catkin_make
catkin_make tests
source devel/setup.bash
devel/lib/letbe/test_calibration_ui_j6_controls
```

Expected: PASS；浏览器静态资源由同一 `calibration_ui_node` 正常提供。

- [ ] **Step 7: 提交 Task 5**

```bash
git add src/letbe/web/calibration_ui/run.html \
        src/letbe/web/calibration_ui/run.js \
        src/letbe/web/calibration_ui/styles.css \
        src/letbe/test/test_calibration_ui_j6_controls.cpp
git commit -m "feat: add explicit run approval controls"
```

---

### Task 6: 文档、全量验证与本地集成

**Files:**
- Modify: `docs/02-frontend-console.md`
- Modify: `docs/07-motion-and-j6.md`
- Modify: `docs/10-troubleshooting.md`
- Verify only: `src/letbe/config/app.yaml`

**Interfaces:**
- Consumes: Tasks 1–5 的最终行为。
- Produces: 操作者流程和空载真机验证清单。

- [ ] **Step 1: 更新操作与故障文档**

必须明确记录：

- 页面“回零位”与“回到拍照姿态”的差异；
- 页面任务按钮直接去 `standby_pose`，不会隐式回零；
- Enter 只完成视觉确认，增强模式下还需等待 `awaiting_execution` 并点击开始；
- 两项增强模式关闭时自动执行；
- `preflight_complete`、`awaiting_execution`、`execution_authorized`、
  `preflight_failed` 的含义；
- IK 越界分支会继续搜索，但所有合法支路均不安全时仍会拒绝。

- [ ] **Step 2: 检查改动边界和用户配置**

Run:

```bash
git diff --check
git diff -- src/letbe/config/app.yaml
git status --short
```

Expected: 只出现操作者原有 `app.yaml` 修改，功能分支没有提交该文件。

- [ ] **Step 3: 完整构建**

Run: `catkin_make`

Expected: `planner_node`、`calibration_ui_node` 和全部库成功链接。

- [ ] **Step 4: 全量测试**

Run:

```bash
catkin_make run_tests
catkin_test_results --verbose
```

Expected: 所有测试 0 errors、0 failures。若公开仓库默认配置契约因操作者本地
`app.yaml` 修改而失败，只可临时 stash 该单文件、测试后立即恢复并核对哈希；不得提交它。

- [ ] **Step 5: 合并回本地 main 并在主目录复验**

执行工作树时使用 `superpowers:finishing-a-development-branch`。仅合并本地 main，不推送
GitHub；合并前后核对 `src/letbe/config/app.yaml` 哈希一致。在主目录重新运行
`catkin_make` 和全量测试，之后只清理本轮创建的工作树和功能分支。

- [ ] **Step 6: 给出空载真机验证顺序**

交付说明必须要求操作者先停止旧 runtime 并从前端重启，然后依次验证：

```text
回零位 -> 运行必选/进阶 -> 到 standby_pose -> Enter
-> 本地/控制器预检 -> awaiting_execution -> 点击开始执行
-> execution_authorized -> 第一块空载运动
```

两项增强模式都关闭时单独验证 Enter 后自动执行。不得把软件测试描述成真机整轮已通过。

- [ ] **Step 7: 提交文档**

```bash
git add docs/02-frontend-console.md docs/07-motion-and-j6.md \
        docs/10-troubleshooting.md
git commit -m "docs: explain explicit execution approval"
```
