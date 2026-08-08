# 标定前端 xArm 运动就绪修复 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 让标定前端的两个现有运动操作在调用 `move_line` 前可靠地把 xArm 准备到可运动状态。

**Architecture:** 新增一个无 ROS 依赖的五步骤顺序执行器，固定执行 clear_err、motion_ctrl、set_mode、set_state、move_line，并在任一步失败时短路。`calibration_ui_node` 创建四个准备服务客户端，把现有 `move_line` 调用接到该执行器最后一步。

**Tech Stack:** C++17、ROS Noetic、xarm_msgs、GoogleTest、catkin

## Global Constraints

- 不新增前端控件。
- 不改变目标位姿、坐标变换、速度、加速度、拍照高度或视觉算法。
- 每次运动前都按 clear_err、motion_ctrl、set_mode 0、set_state 0 的顺序准备。
- 任一步失败都立即停止，绝不调用后续步骤或 move_line。
- 当前目录不是 Git worktree，因此不执行提交步骤。

---

### Task 1: 在两个标定运动入口前执行统一的 xArm 准备流程

**Files:**
- Create: `src/letbe/include/letbe/xarm_prepared_move.h`
- Create: `src/letbe/test/test_xarm_prepared_move.cpp`
- Modify: `src/letbe/src/calibration_ui_node.cpp:20-30, 451-453, 1351-1380, 2366-2372`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Produces: `bool ExecutePreparedXArmMove(const XArmMotionStep& clear_err, const XArmMotionStep& motion_ctrl, const XArmMotionStep& set_mode, const XArmMotionStep& set_state, const XArmMotionStep& move_line, std::string* error)`
- `XArmMotionStep` is `std::function<bool(std::string*)>`.
- `calibration_ui_node::CallMoveLine` remains the two HTTP handlers' single movement entry point.

- [ ] **Step 1: Write the failing orchestration tests**

Create `test_xarm_prepared_move.cpp` with:

```cpp
TEST(XArmPreparedMoveTest, RunsPreparationThenMoveInFixedOrder) {
  std::vector<std::string> calls;
  auto step = [&calls](const std::string& name) {
    return [&calls, name](std::string*) {
      calls.push_back(name);
      return true;
    };
  };
  std::string error;
  EXPECT_TRUE(ExecutePreparedXArmMove(
      step("clear_err"), step("motion_ctrl"), step("set_mode"),
      step("set_state"), step("move_line"), &error));
  EXPECT_EQ(calls, (std::vector<std::string>{
                       "clear_err", "motion_ctrl", "set_mode",
                       "set_state", "move_line"}));
  EXPECT_TRUE(error.empty());
}

TEST(XArmPreparedMoveTest, StopsBeforeMoveWhenPreparationFails) {
  std::vector<std::string> calls;
  auto ok = [&calls](const std::string& name) {
    return [&calls, name](std::string*) {
      calls.push_back(name);
      return true;
    };
  };
  auto fail = [&calls](std::string* error) {
    calls.push_back("motion_ctrl");
    *error = "service returned ret=1";
    return false;
  };
  std::string error;
  EXPECT_FALSE(ExecutePreparedXArmMove(
      ok("clear_err"), fail, ok("set_mode"), ok("set_state"),
      ok("move_line"), &error));
  EXPECT_EQ(calls,
            (std::vector<std::string>{"clear_err", "motion_ctrl"}));
  EXPECT_EQ(error, "motion_ctrl: service returned ret=1");
}
```

- [ ] **Step 2: Build the new test and verify RED**

Add only the gtest target to `CMakeLists.txt`, then run:

```bash
catkin_make --pkg letbe --make-args test_xarm_prepared_move
```

Expected: compilation fails because `letbe/xarm_prepared_move.h` and
`ExecutePreparedXArmMove` do not exist.

- [ ] **Step 3: Implement the minimal header-only executor**

Create `xarm_prepared_move.h`. It calls the five supplied functions in the
declared order. For each failure it prefixes the step name to the step's
detail, returns false immediately, and never calls later functions.

- [ ] **Step 4: Verify GREEN for the focused test**

Run:

```bash
catkin_make --pkg letbe --make-args test_xarm_prepared_move
./devel/lib/letbe/test_xarm_prepared_move
```

Expected: both tests pass.

- [ ] **Step 5: Connect the executor to the calibration node**

In `calibration_ui_node.cpp`:

- include `xarm_msgs/ClearErr.h`, `xarm_msgs/SetAxis.h`,
  `xarm_msgs/SetInt16.h`, and `letbe/xarm_prepared_move.h`;
- create service clients from the four configured service names during
  `Init`;
- rename the current direct implementation to `CallMoveLineRaw`;
- make `CallMoveLine` call `ExecutePreparedXArmMove`;
- each ROS wrapper checks service existence, transport success, and
  `response.ret == 0`;
- motion_ctrl sends `id=8, data=1`;
- set_mode and set_state each send `data=0`.

The existing `HandleMoveSelected` and `HandleMoveStandby` calls stay
unchanged because both already call `CallMoveLine`.

- [ ] **Step 6: Run full verification**

Run:

```bash
catkin_make --pkg letbe
catkin_make run_tests_letbe
catkin_test_results build/test_results/letbe
node --check src/letbe/web/calibration_ui/app.js
```

Expected: build succeeds; all tests report zero errors and failures; the
front-end syntax check exits zero.

- [ ] **Step 7: Perform non-motion live readiness verification**

After the user connects the robot, start the standard UI and xArm driver.
Invoke only clear_err、motion_ctrl、set_mode 0、set_state 0, then read one
`/xarm/xarm_states` message.

Expected: `err=0`, `mode=0`, and state is no longer 4 or 5. Do not call
move_line until the user separately confirms that the physical workspace is
safe.
