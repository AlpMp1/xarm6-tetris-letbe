# Calibration UI Workspace Inheritance Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Ensure every ROS process launched by the calibration UI uses the same Catkin environment from which the UI itself was started.

**Architecture:** Remove the shell prefixes that change directory and source a second workspace before launching child processes. Keep the legacy `workspace_root` launch argument as an ignored compatibility input, expose the inherited package/environment paths in startup logs, and protect the four launch paths with a source-level regression test that is safe to run without robot hardware.

**Tech Stack:** ROS Noetic, Catkin, C++17, GoogleTest, roslaunch.

## Global Constraints

- Do not modify or stage `src/letbe/config/app.yaml`.
- Camera, rectification, xArm driver, and full-system child processes must inherit the UI process environment.
- Do not source a workspace inside any child-process command, and use
  non-login `bash -c` so shell startup files cannot replace the inherited
  environment.
- Keep the existing HTTP endpoints and process lifecycle behavior unchanged.
- Retain `workspace_root` as an accepted launch argument, but do not use it to select binaries.

---

## File Structure

- `src/letbe/src/calibration_ui_node.cpp`: stop overriding child environments and log inherited ROS provenance.
- `src/letbe/launch/calibration_ui.launch`: make the compatibility-only `workspace_root` default empty.
- `src/letbe/test/test_calibration_ui_workspace_inheritance.cpp`: hardware-free regression guard for all four child launch commands and the launch default.
- `src/letbe/CMakeLists.txt`: register the regression test and add the `roslib` dependency used for package-path diagnostics.
- `src/letbe/package.xml`: declare the `roslib` dependency.

### Task 1: Lock the broken launch behavior with a failing test

**Files:**
- Create: `src/letbe/test/test_calibration_ui_workspace_inheritance.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Consumes: `LETBE_CALIBRATION_UI_SOURCE_PATH` and `LETBE_CALIBRATION_UI_LAUNCH_PATH` compile definitions.
- Produces: `test_calibration_ui_workspace_inheritance`, a hardware-free GoogleTest executable.

- [ ] **Step 1: Add the regression test**

Create a test that reads the production source and launch XML, then asserts:

```cpp
TEST(CalibrationUiWorkspaceInheritance, ChildCommandsDoNotResourceWorkspace) {
  const std::string source = ReadFile(LETBE_CALIBRATION_UI_SOURCE_PATH);
  EXPECT_EQ(source.find("source devel/setup.bash"), std::string::npos);
  EXPECT_NE(source.find("roslaunch orbbec_camera gemini_330_series.launch"),
            std::string::npos);
  EXPECT_NE(source.find("ROS_NAMESPACE=/camera/color rosrun image_proc image_proc"),
            std::string::npos);
  EXPECT_NE(source.find("roslaunch xarm_bringup xarm6_server.launch"),
            std::string::npos);
  EXPECT_NE(source.find("roslaunch letbe full_system.launch"),
            std::string::npos);
  EXPECT_NE(source.find("::execl(\"/bin/bash\", \"bash\", \"-c\""),
            std::string::npos);
  EXPECT_EQ(source.find("::execl(\"/bin/bash\", \"bash\", \"-lc\""),
            std::string::npos);
}

TEST(CalibrationUiWorkspaceInheritance, LegacyWorkspaceArgumentDefaultsEmpty) {
  const std::string launch = ReadFile(LETBE_CALIBRATION_UI_LAUNCH_PATH);
  EXPECT_NE(launch.find("<arg name=\"workspace_root\" default=\"\"/>"),
            std::string::npos);
  EXPECT_EQ(launch.find("default=\"/home/lhy/xarm_ws\""), std::string::npos);
}
```

Register it inside `if(CATKIN_ENABLE_TESTING)` and pass both absolute source paths with `target_compile_definitions`.

- [ ] **Step 2: Build and run the test to verify RED**

Run:

```bash
source /opt/ros/noetic/setup.bash
catkin_make -DCATKIN_ENABLE_TESTING=ON --pkg letbe
catkin_make run_tests_letbe_gtest_test_calibration_ui_workspace_inheritance
```

Expected: both tests fail because the production source still contains `source devel/setup.bash` and the launch argument still defaults to `/home/lhy/xarm_ws`.

- [ ] **Step 3: Commit the failing regression test**

```bash
git add src/letbe/CMakeLists.txt src/letbe/test/test_calibration_ui_workspace_inheritance.cpp
git commit -m "test: guard frontend workspace inheritance"
```

### Task 2: Make child processes inherit the frontend environment

**Files:**
- Modify: `src/letbe/src/calibration_ui_node.cpp:489-495,997-1020,1075-1077,3149-3153`
- Modify: `src/letbe/launch/calibration_ui.launch:2-11`
- Modify: `src/letbe/CMakeLists.txt:6-28`
- Modify: `src/letbe/package.xml:12-18`

**Interfaces:**
- Consumes: environment variables inherited by `calibration_ui_node`, especially `ROS_PACKAGE_PATH`, `CMAKE_PREFIX_PATH`, `PYTHONPATH`, and `LD_LIBRARY_PATH`.
- Produces: direct `roslaunch`/`rosrun` child commands that preserve that environment.

- [ ] **Step 1: Remove all workspace-switching shell prefixes**

Change the four command constructions to begin directly with their ROS command:

```cpp
command << "roslaunch orbbec_camera gemini_330_series.launch ";

const std::string command =
    "ROS_NAMESPACE=/camera/color rosrun image_proc image_proc";

const std::string command =
    "roslaunch xarm_bringup xarm6_server.launch robot_ip:=" + ip +
    " report_type:=normal";

command << "roslaunch letbe full_system.launch "
        << "app_config_path:=" << ShellQuote(app_config_path_) << " ";
```

Do not change endpoint routing, xArm IP validation, runtime configuration
writing, or `StartProcess` lifecycle behavior. Change only the shell mode
inside `StartProcess` from login `bash -lc` to non-login `bash -c`; keep its
process-group and exit handling unchanged.

- [ ] **Step 2: Keep the old launch argument without letting it select binaries**

Set the launch default to empty:

```xml
<arg name="workspace_root" default=""/>
```

Continue reading the private parameter for compatibility. If it is non-empty, log one warning that it is ignored because child processes inherit the frontend environment.

- [ ] **Step 3: Log the actual inherited ROS provenance**

Add `roslib` to `find_package(catkin REQUIRED COMPONENTS ...)`, `CATKIN_DEPENDS`,
and `package.xml`. Include `<cstdlib>` and `<ros/package.h>`, then add:

```cpp
std::string EnvironmentValue(const char* name) {
  const char* value = std::getenv(name);
  return value == nullptr ? "<unset>" : std::string(value);
}
```

Log the resolved package and inherited search path during `Init()`:

```cpp
ROS_INFO_STREAM("calibration UI ROS provenance: letbe="
                << ros::package::getPath("letbe")
                << ", ROS_PACKAGE_PATH="
                << EnvironmentValue("ROS_PACKAGE_PATH"));
```

`EnvironmentValue(const char* name)` returns the environment value or `"<unset>"`; it does not mutate the environment.

- [ ] **Step 4: Run the targeted test to verify GREEN**

Run:

```bash
source /opt/ros/noetic/setup.bash
catkin_make -DCATKIN_ENABLE_TESTING=ON --pkg letbe
catkin_make run_tests_letbe_gtest_test_calibration_ui_workspace_inheritance
catkin_test_results build/test_results/letbe
```

Expected: the new suite reports 2 tests and 0 failures.

- [ ] **Step 5: Commit the implementation**

```bash
git add src/letbe/src/calibration_ui_node.cpp src/letbe/launch/calibration_ui.launch src/letbe/CMakeLists.txt src/letbe/package.xml
git commit -m "fix: inherit frontend ROS workspace"
```

### Task 3: Verify the complete build and runtime provenance

**Files:**
- Verify only; do not modify configuration.

**Interfaces:**
- Consumes: the repaired worktree's `devel/setup.bash`.
- Produces: build/test evidence and one canonical frontend command.

- [ ] **Step 1: Run the full package test suite**

```bash
source /opt/ros/noetic/setup.bash
catkin_make -DCATKIN_ENABLE_TESTING=ON
catkin_make run_tests_letbe
catkin_test_results build/test_results/letbe
```

Expected: zero failures.

- [ ] **Step 2: Start the frontend from the repaired worktree**

```bash
cd /home/lhy/xarm_ws/.worktrees/j6-joint-transfer
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

Expected startup log contains:

```text
calibration UI ROS provenance: letbe=/home/lhy/xarm_ws/.worktrees/j6-joint-transfer/src/letbe
```

- [ ] **Step 3: Verify child executable paths and planning services**

After starting xArm and one runtime session from the UI, run:

```bash
ps -eo args | rg '/(calibration_ui_node|planner_node|move_service_node|xarm_driver_node)'
rosservice list | rg '^/xarm/(solve_ik|solve_fk|check_joint_path)$'
```

Expected: every executable path begins with `/home/lhy/xarm_ws/.worktrees/j6-joint-transfer/devel/`, and all three planning services are listed.

- [ ] **Step 4: Inspect repository scope**

```bash
git status --short
git log -3 --oneline
```

Expected: `src/letbe/config/app.yaml` remains the only unrelated user modification; implementation commits do not contain it.
