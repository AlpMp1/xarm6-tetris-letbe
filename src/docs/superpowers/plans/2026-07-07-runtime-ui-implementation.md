# Runtime UI Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build an independent `/run.html` workbench for正式运行, with camera/rectified/xArm startup, editable whitelisted runtime parameters, required/advanced execution starts, dry-run vision precheck, and preserved OpenCV confirmation windows.

**Architecture:** Reuse `calibration_ui_node` as the local workbench backend and add one runtime process slot plus config read/write APIs. Keep `planner_node` responsible for vision and execution, but add non-interactive advanced-task parameters so the web UI can start advanced runs without terminal prompts. Use a conservative whitelist config writer that edits only approved `app.yaml` paths and backs up before atomic replacement.

**Tech Stack:** ROS1 Noetic, C++17, OpenCV HighGUI, `xarm_msgs`, existing POSIX local HTTP server, plain HTML/CSS/JavaScript.

---

## Execution Notes

- `/home/lhy/xarm_ws/src` is not a valid git repository in this environment; do not rely on commits or `git diff`.
- Do not add external YAML libraries. Implement a small whitelist text writer for the specific `app.yaml` paths exposed by `/run.html`.
- Use TDD where focused unit tests are feasible: config writer and advanced non-interactive config parsing.
- Do not change the OpenCV confirmation window behavior except for allowing advanced parameters to bypass `/dev/tty`.

## File Structure

- Modify `letbe/include/letbe/runtime_config.h`: add optional advanced-run fields to `ExecutionConfig`.
- Modify `letbe/src/runtime_config.cpp`: load and validate advanced-run fields.
- Modify `letbe/src/planner_node.cpp`: use configured advanced expected total/order when present; otherwise keep terminal prompts.
- Modify `letbe/launch/full_system.launch`: expose launch args for task entry mode, advanced total/order, dry-run, and confirmation.
- Create `letbe/include/letbe/runtime_config_writer.h`: whitelist runtime config patch API.
- Create `letbe/src/runtime_config_writer.cpp`: backup + text replacement + atomic write for approved paths.
- Create `letbe/test/test_runtime_config_writer.cpp`: writer tests for scalar, array, nested map, and Z model last coefficient.
- Modify `letbe/CMakeLists.txt`: build `runtime_config_writer` into `letbe_calibration` or a small library target and register tests.
- Modify `letbe/src/calibration_ui_node.cpp`: serve run assets, expose config metadata, save config, manage runtime process, reuse standby move.
- Create `letbe/web/calibration_ui/run.html`: runtime workbench markup.
- Create `letbe/web/calibration_ui/run.js`: runtime API client, parameter rendering, advanced color sequence UI.
- Modify `letbe/web/calibration_ui/styles.css`: shared operational layout additions for runtime page.
- Modify `letbe/COMMON_COMMANDS.md`: document `/run.html`.

## Task 1: Advanced Run Parameters

**Files:**
- Modify: `letbe/include/letbe/runtime_config.h`
- Modify: `letbe/src/runtime_config.cpp`
- Modify: `letbe/src/planner_node.cpp`
- Modify: `letbe/launch/full_system.launch`

- [ ] **Step 1: Add advanced fields to `ExecutionConfig`**

Add fields:

```cpp
int advanced_expected_total = 0;
std::vector<std::string> advanced_color_order;
```

`0` means “not configured by launch/UI”.

- [ ] **Step 2: Load fields in `LoadConfig`**

In `letbe/src/runtime_config.cpp`, after `execution/task_entry_mode` validation, load:

```cpp
private_nh.param("execution/advanced_expected_total",
                 config->execution.advanced_expected_total,
                 config->execution.advanced_expected_total);
if (config->execution.advanced_expected_total < 0 ||
    config->execution.advanced_expected_total > 35) {
  if (error != nullptr) {
    *error = "execution/advanced_expected_total must be 0 or 1..35";
  }
  return false;
}
```

Then add helper `ReadOptionalStringVector(private_nh, "execution/advanced_color_order", &config->execution.advanced_color_order, error)` mirroring `ReadOptionalFloatVector`, but accepting only string arrays.

- [ ] **Step 3: Add planner conversion helper**

In `planner_node.cpp`, add:

```cpp
bool ConfigureAdvancedTaskFromConfig() {
  if (config_.execution.advanced_expected_total <= 0 &&
      config_.execution.advanced_color_order.empty()) {
    return false;
  }
  if (config_.execution.advanced_expected_total < 1 ||
      config_.execution.advanced_expected_total > 35) {
    ROS_ERROR("execution/advanced_expected_total must be 1..35 for non-interactive advanced mode");
    return false;
  }
  std::vector<PieceColor> parsed;
  for (const std::string& token : config_.execution.advanced_color_order) {
    PieceColor color = PieceColor::UNKNOWN;
    if (!ParseColorToken(token, &color)) {
      ROS_ERROR_STREAM("invalid execution/advanced_color_order token: " << token);
      return false;
    }
    parsed.push_back(color);
  }
  if (parsed.empty()) {
    ROS_ERROR("execution/advanced_color_order must not be empty for non-interactive advanced mode");
    return false;
  }
  advanced_expected_total_ = config_.execution.advanced_expected_total;
  advanced_color_order_ = parsed;
  ROS_WARN_STREAM("advanced task configured from params: expected_total="
                  << advanced_expected_total_
                  << ", color_order=" << FormatColorOrder(advanced_color_order_));
  return true;
}
```

- [ ] **Step 4: Use helper in advanced entry**

In `PlannerNode::Init()`, replace direct `ConfigureAdvancedTask()` call with:

```cpp
if (!ConfigureAdvancedTaskFromConfig() && !ConfigureAdvancedTask()) {
  ROS_WARN("advanced task setup cancelled");
  return false;
}
```

This preserves terminal prompting if UI parameters are absent.

- [ ] **Step 5: Extend `full_system.launch`**

Add args:

```xml
<arg name="dry_run" default="false"/>
<arg name="task_entry_mode" default="required"/>
<arg name="advanced_expected_total" default="0"/>
<arg name="advanced_color_order" default="[]"/>
```

Set planner params:

```xml
<param name="execution/dry_run" value="$(arg dry_run)"/>
<param name="execution/task_entry_mode" value="$(arg task_entry_mode)"/>
<param name="execution/advanced_expected_total" value="$(arg advanced_expected_total)"/>
<rosparam param="execution/advanced_color_order" subst_value="true">$(arg advanced_color_order)</rosparam>
```

Keep `move_service_node` loading `app.yaml` without these launch overrides.

- [ ] **Step 6: Verify build**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
```

Expected: `planner_node`, `move_service_node`, and `calibration_ui_node` build successfully.

## Task 2: Whitelisted Runtime Config Writer

**Files:**
- Create: `letbe/include/letbe/runtime_config_writer.h`
- Create: `letbe/src/runtime_config_writer.cpp`
- Create: `letbe/test/test_runtime_config_writer.cpp`
- Modify: `letbe/CMakeLists.txt`

- [ ] **Step 1: Write failing tests**

Create tests covering:

```cpp
TEST(RuntimeConfigWriterTest, UpdatesScalarAndKeepsComments)
TEST(RuntimeConfigWriterTest, UpdatesInlineArray)
TEST(RuntimeConfigWriterTest, UpdatesNestedMapValue)
TEST(RuntimeConfigWriterTest, UpdatesOnlyLastZCoefficient)
TEST(RuntimeConfigWriterTest, RejectsUnknownPath)
```

Use a temporary `app.yaml` string containing `vision`, `execution`, `move_service`, `path_optimization`, `yaw_continuity`, and `advanced_strategy`.

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_runtime_config_writer
```

Expected before implementation: target or header missing.

- [ ] **Step 2: Define writer API**

Header:

```cpp
namespace letbe::runtime_config_writer {

enum class ValueType { kBool, kInt, kDouble, kString, kDoubleArray, kStringArray };

struct ConfigValue {
  ValueType type;
  bool bool_value = false;
  int int_value = 0;
  double double_value = 0.0;
  std::string string_value;
  std::vector<double> double_array;
  std::vector<std::string> string_array;
};

struct ConfigPatch {
  std::string path;
  ConfigValue value;
};

struct ConfigWriteResult {
  std::filesystem::path backup_path;
};

bool WriteRuntimeConfig(const std::filesystem::path& config_path,
                        const std::vector<ConfigPatch>& patches,
                        const std::string& backup_suffix,
                        ConfigWriteResult* result,
                        std::string* error);

}  // namespace letbe::runtime_config_writer
```

- [ ] **Step 3: Implement whitelist**

Allowed paths must exactly match exposed UI fields:

- `vision/*` fields listed in the design.
- `execution/standby_pose`
- `execution/prepare_mvacc`, `execution/prepare_mvvelo`, `execution/prepare_mvtime`, `execution/prepare_mvradii`
- `execution/pick_x_offset_mm/{yellow,purple,green,blue,orange,brown,red}`
- `execution/task_entry_mode`
- `execution/advanced_expected_total`
- `execution/advanced_color_order`
- `move_service/up_height_mm`
- `move_service/approach_height_delta_mm`
- `move_service/move_mvacc`, `move_service/move_mvvelo`, `move_service/move_mvtime`, `move_service/move_mvradii`
- `move_service/suction_enabled`
- `move_service/suction_on_delay_sec`, `move_service/suction_settle_sec`, `move_service/suction_off_delay_sec`, `move_service/release_settle_sec`
- `move_service/place_release_above_enabled`, `move_service/place_release_above_delta_mm`, `move_service/place_release_above_dwell_sec`
- `move_service/pick_z_model/coefficients[last]`
- `move_service/place_z_model/coefficients[last]`
- `path_optimization/enabled`, `path_optimization/mode`, `path_optimization/translation_weight`, `path_optimization/rotation_weight`, `path_optimization/translation_norm_mm`, `path_optimization/rotation_norm_rad`
- `yaw_continuity/enabled`, `yaw_continuity/j6_guard_enabled`, `yaw_continuity/j6_feedback_required`, `yaw_continuity/j6_reset_threshold_rad`, `yaw_continuity/j6_abort_threshold_rad`
- `advanced_strategy/mode`, `advanced_strategy/beam_width`, `advanced_strategy/max_expand_per_state`, `advanced_strategy/max_search_nodes`, `advanced_strategy/max_search_time_sec`, `advanced_strategy/fallback_to_support_first`

Reject anything else with `unsupported runtime config path: <path>`.

- [ ] **Step 4: Implement text replacement**

Use indentation-based block lookup:

1. Split path by `/`.
2. Walk YAML lines by indent: top-level key indent 0, child key indent 2, nested child indent 4.
3. For scalar paths, replace only the matching line while preserving indentation and key.
4. For inline arrays, replace with `[a, b, c]`.
5. For `coefficients[last]`, find the `coefficients:` line under the model block, parse the following inline array, replace the last number, and write the array back on the existing array line.

Format:

- bool: `true` / `false`
- int: decimal integer
- double: fixed with enough precision, trim trailing zeros but keep `0.0` for zero if the previous value had a decimal
- string: quoted with JSON-style escaping
- string array: `["RED", "BLUE"]`
- double array: `[330.0, 0.0, 485.0, 3.14, 0.0, 0.0]`

- [ ] **Step 5: Back up and atomically write**

Mirror existing config writer behavior:

```cpp
const auto backup = config_path.string() + ".bak." + backup_suffix;
std::filesystem::copy_file(config_path, backup, std::filesystem::copy_options::overwrite_existing, ec);
write config_path + ".tmp";
std::filesystem::rename(tmp_path, config_path, ec);
```

- [ ] **Step 6: Verify tests**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_runtime_config_writer
```

Expected: all runtime config writer tests pass.

## Task 3: Backend Run APIs

**Files:**
- Modify: `letbe/src/calibration_ui_node.cpp`
- Modify: `letbe/CMakeLists.txt`

- [ ] **Step 1: Serve runtime assets**

Add routes:

```cpp
if (request.path == "/run.html") return ServeFile("run.html");
if (request.path == "/run.js") return ServeFile("run.js");
```

Reuse `styles.css`.

- [ ] **Step 2: Add runtime process state**

Add:

```cpp
ProcessInfo runtime_;
```

Initialize `runtime_.name = "runtime";` in `Init()`. Stop it in `Spin()` shutdown.

- [ ] **Step 3: Add `/api/run/status`**

Return JSON:

```json
{
  "runtime": {"pid": 123, "running": true, "command": "..."},
  "defaults": {"robot_ip": "..."},
  "config_path": "/home/lhy/xarm_ws/src/letbe/config/app.yaml"
}
```

- [ ] **Step 4: Add `/api/run/config`**

Use current `config_` to return grouped values and metadata. For each field include:

```json
{
  "path": "vision/erode_kernel_size",
  "label": "腐蚀核大小",
  "type": "int",
  "value": 2,
  "help": "越大轮廓越瘦；O/I 漏识别时先减小。"
}
```

Z model fields return model type and full coefficients:

```json
{
  "path": "move_service/pick_z_model/coefficients[last]",
  "label": "抓取 Z 整体偏移",
  "model_type": "quadratic",
  "coefficients": [ ... ],
  "value": 96.89906369680709
}
```

- [ ] **Step 5: Add config patch parsing**

Accept `application/x-www-form-urlencoded` form fields where keys are config paths and values are strings. Convert each path based on whitelist type into `ConfigPatch`.

For arrays:

- `execution/standby_pose` accepts comma-separated six numbers.
- `execution/advanced_color_order` accepts comma-separated tokens.

- [ ] **Step 6: Add `/api/run/config/save`**

Call `runtime_config_writer::WriteRuntimeConfig(app_config_path_, patches, NowStamp(), &result, &error)`.

After successful write, reload `config_` by re-calling `LoadConfig(pnh_, &config_, &error)` so the standby button and returned defaults use the new values.

Return:

```json
{"backup_path": "..."}
```

- [ ] **Step 7: Add run command builder**

Build commands:

Required:

```bash
cd /home/lhy/xarm_ws && source devel/setup.bash && roslaunch letbe full_system.launch task_entry_mode:=required dry_run:=false wait_for_vision_window_confirm:=true
```

Advanced:

```bash
cd /home/lhy/xarm_ws && source devel/setup.bash && roslaunch letbe full_system.launch task_entry_mode:=advanced dry_run:=false wait_for_vision_window_confirm:=true advanced_expected_total:=<n> advanced_color_order:='[RED,BLUE]'
```

Vision precheck:

```bash
cd /home/lhy/xarm_ws && source devel/setup.bash && roslaunch letbe full_system.launch task_entry_mode:=required dry_run:=true wait_for_vision_window_confirm:=true
```

- [ ] **Step 8: Add start/stop APIs**

Routes:

```cpp
POST /api/run/required/start
POST /api/run/advanced/start
POST /api/run/vision-check/start
POST /api/run/stop
```

All start handlers:

1. Reject if `runtime_` is already running.
2. Save config patches first.
3. Start runtime command.
4. Return command and backup path.

`/api/run/stop` stops only `runtime_`.

- [ ] **Step 9: Verify backend builds**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
```

Expected: `calibration_ui_node` links with runtime config writer.

## Task 4: Runtime Frontend

**Files:**
- Create: `letbe/web/calibration_ui/run.html`
- Create: `letbe/web/calibration_ui/run.js`
- Modify: `letbe/web/calibration_ui/styles.css`

- [ ] **Step 1: Create page shell**

`run.html` structure:

```html
<header class="status-bar">
  <div class="brand">letbe 正式运行工作台</div>
  <div class="status-pill" id="cameraStatus">camera</div>
  <div class="status-pill" id="rectifiedStatus">rectified</div>
  <div class="status-pill" id="xarmStatus">xArm</div>
  <div class="status-pill" id="runtimeStatus">runtime</div>
  <a class="nav-link" href="/index.html">标定工作台</a>
</header>
```

Main layout:

- left side: camera, rectified, xArm, run controls.
- right side: parameter groups.
- bottom: logs.

- [ ] **Step 2: Implement `run.js` API helpers**

Functions:

```js
async function getJson(path) { ... }
async function post(path, params = {}) { ... }
function toast(message, level = "info") { ... }
```

Reuse the response envelope behavior from `app.js`.

- [ ] **Step 3: Render preparation controls**

Bind:

- `/api/process/camera/start`
- `/api/process/camera/stop`
- `/api/process/rectified/start`
- `/api/process/rectified/stop`
- `/api/process/xarm/start`
- `/api/process/xarm/stop`
- `/api/robot/move-standby`

The xArm IP input is filled from backend default only until the user edits it.

- [ ] **Step 4: Render parameter groups from metadata**

For each field:

```html
<label class="param-row">
  <span>腐蚀核大小 <code>vision/erode_kernel_size</code></span>
  <input ...>
  <small>越大轮廓越瘦；O/I 漏识别时先减小。</small>
</label>
```

Use:

- checkbox for bool.
- number input for int/double.
- text input for arrays.
- select for enums (`path_optimization/mode`, `advanced_strategy/mode`).

- [ ] **Step 5: Implement advanced color sequence UI**

Use mapping:

```js
const COLORS = [
  ["RED", "红"],
  ["BROWN", "棕"],
  ["YELLOW", "黄"],
  ["PURPLE", "紫"],
  ["GREEN", "绿"],
  ["BLUE", "蓝"],
  ["ORANGE", "橙"],
];
```

Click appends token. Render chips as `红 RED`. Provide “删除最后一个” and “清空顺序”.

- [ ] **Step 6: Build payload**

Collect all rendered parameter inputs into a plain object keyed by config path. For advanced start, override:

```js
payload["execution/task_entry_mode"] = "advanced";
payload["execution/advanced_expected_total"] = advancedTotal;
payload["execution/advanced_color_order"] = advancedOrder.join(",");
```

For required start:

```js
payload["execution/task_entry_mode"] = "required";
payload["execution/advanced_expected_total"] = 0;
payload["execution/advanced_color_order"] = "";
```

- [ ] **Step 7: Bind save and run buttons**

Buttons:

- 保存参数 -> `/api/run/config/save`
- 运行必选任务 -> `/api/run/required/start`
- 运行进阶任务 -> `/api/run/advanced/start`
- 视觉预检 -> `/api/run/vision-check/start`
- 停止运行 -> `/api/run/stop`

Show success feedback including backup path.

- [ ] **Step 8: Style for readable but dense operation**

Add CSS:

- `.run-shell`
- `.run-side`
- `.param-section`
- `.param-grid`
- `.param-row`
- `.param-help`
- `.color-buttons`
- `.color-chip`
- `.danger-row`

Keep cards at existing 8px radius and avoid nested cards.

- [ ] **Step 9: Check JS syntax**

Run:

```bash
cd /home/lhy/xarm_ws/src
node --check letbe/web/calibration_ui/run.js
```

Expected: no output, exit 0.

## Task 5: Verification and Documentation

**Files:**
- Modify: `letbe/COMMON_COMMANDS.md`

- [ ] **Step 1: Document runtime page**

Add after calibration UI section:

```markdown
## 1.2 启动正式运行工作台

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

打开：

```text
http://localhost:8088/run.html
```

运行页可启动相机、rectified、xArm，保存运行参数，启动必选任务、进阶任务或视觉预检。正式运行仍会弹出原 OpenCV 视觉确认窗口。
```

- [ ] **Step 2: Run unit tests**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_runtime_config_writer
```

Expected: all tests pass.

- [ ] **Step 3: Run existing calibration tests**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make run_tests_letbe_gtest_test_calibration_fit
catkin_make run_tests_letbe_gtest_test_calibration_config_writer
```

Expected: existing tests still pass.

- [ ] **Step 4: Build package**

Run:

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
```

Expected: all letbe targets build.

- [ ] **Step 5: Smoke test UI APIs with temp config**

Launch:

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
cp src/letbe/config/app.yaml /tmp/letbe_run_ui_app.yaml
roslaunch letbe calibration_ui.launch http_port:=18091 app_config_path:=/tmp/letbe_run_ui_app.yaml
```

In another terminal:

```bash
curl -fsS http://localhost:18091/run.html >/tmp/run.html
curl -fsS http://localhost:18091/api/run/config >/tmp/run-config.json
curl -fsS -X POST http://localhost:18091/api/run/config/save \
  -d 'vision/erode_kernel_size=2' \
  -d 'move_service/pick_z_model/coefficients[last]=96.5'
curl -fsS -X POST http://localhost:18091/api/run/vision-check/start \
  -d 'vision/erode_kernel_size=2'
curl -fsS -X POST http://localhost:18091/api/run/vision-check/start \
  -d 'vision/erode_kernel_size=2'
curl -fsS -X POST http://localhost:18091/api/run/stop
```

Expected:

- `/run.html` returns HTML.
- `/api/run/config` returns Chinese labels and config paths.
- save returns a backup path under `/tmp/letbe_run_ui_app.yaml.bak.*`.
- first vision-check start succeeds or reaches a launch-level runtime command.
- second vision-check start is rejected while runtime is running.
- stop succeeds.

- [ ] **Step 6: Final process cleanup**

Run:

```bash
pgrep -af "roslaunch letbe calibration_ui|calibration_ui_node|full_system.launch|planner_node|move_service_node"
```

Expected: no processes left unless intentionally started for the user.

## Self-Review

- Spec coverage: plan covers `/run.html`, camera/rectified/xArm controls, standby button, Chinese labels with config keys, whitelisted config saving, required/advanced independent starts, advanced color buttons, visual precheck, runtime process mutex, and no embedded confirmation window.
- Placeholder scan: no `TBD`, `TODO`, or open implementation blanks remain.
- Type consistency: advanced order uses string tokens in config, converts to `PieceColor` only in `planner_node`, and frontend sends comma-separated tokens to backend.
