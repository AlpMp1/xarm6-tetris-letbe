# letbe Calibration UI Design

Date: 2026-07-06

## Purpose

Build a local calibration and debug UI for `letbe` that replaces the current
multi-command calibration workflow with one guided interface.

The first implementation focuses on XY calibration only:

- `calibration.pick_transform`: camera pixel `(u, v)` to robot pick-plane
  `(x, y)`.
- `calibration.place_transform`: board-local `(x, y)` to robot place-plane
  `(x, y)`.

Z models stay on the existing workflow for now. The UI may display predicted Z
values and warnings, but it must not fit or write `pick_z_model` or
`place_z_model` in the first version.

## Existing System Summary

The current `letbe` package already has the core pieces needed for calibration:

- `config/app.yaml` stores camera, vision, calibration, execution, and move
  service settings.
- `runtime_config.{h,cpp}` loads typed affine/homography transforms and plane or
  quadratic Z models.
- `VisionPipeline` converts images to targets and robot commands. It applies
  `pick_transform` to target pick pixels and `place_transform` to board
  coordinates.
- `camera_to_arm_test_node` verifies pick pixels by moving to the predicted
  robot point.
- `tray_to_arm_test_node` verifies board coordinates by moving to the predicted
  robot point.
- `bd_square_center_extract` extracts orange square top-face centers from a
  saved image.
- `bd_xarm_get_pose_ros` records the current xArm TCP pose into a CSV row.
- `bd_planar_fit` fits affine or homography XY transforms and reports RMS,
  max error, and leave-one-out RMS.

The problem is workflow fragmentation: camera startup, rectified image startup,
xArm startup, frame capture, pixel extraction, pose recording, fitting, and YAML
editing all require separate commands. The new UI should compose these existing
capabilities without changing the vision or execution semantics.

## Chosen Approach

Implement a local web UI backed by a ROS C++ node.

New backend:

```text
calibration_ui_node
```

New frontend static files:

```text
letbe/web/calibration_ui/index.html
letbe/web/calibration_ui/app.js
letbe/web/calibration_ui/styles.css
```

The backend is the only layer that talks to ROS, starts processes, reads or
writes files, performs fitting, and moves the robot. The browser UI only calls
backend HTTP/WebSocket APIs and renders state.

The backend is the state authority. Frontend disabled states improve usability,
but every mutating API must repeat the same session, label, image, fit, and robot
safety checks before it changes files or moves the arm.

This approach keeps the robot and file logic inside `letbe`, while allowing a
usable interface with forms, tables, image preview, logs, and safe button states.

## Scope

In scope:

- Start/stop and monitor camera, rectified image processing, and xArm processes.
- Edit only `color_exposure` and `color_gain` for camera launch.
- Edit xArm IP; the public default is empty and must be entered by the operator.
- Show live camera preview.
- Capture pick calibration frames after live preview confirmation.
- Extract pick pixels with optional HSV top-face refinement.
- Create independent pick and place session directories.
- Use the old configured transform to pre-move the robot to a selected point at
  a configurable safe height.
- Provide guarded XYZ jog controls.
- Record the current xArm TCP pose into selected CSV rows.
- Fit pick and place XY transforms.
- Show fit quality and per-point residuals.
- Back up and replace only the selected transform in `config/app.yaml`.

Out of scope for the first version:

- Z model fitting or writing.
- Full 34-step execution.
- Suction control.
- Deleting sessions.
- Remote access, authentication, or multi-user editing.
- Changing core `VisionPipeline`, `TargetDetector`, `move_service_node`, or
  xArm/Orbbec packages.

## Architecture

### Backend Modules

`ProcessManager`

- Starts and stops only processes launched by this UI.
- Tracks PID, command, state, start time, exit code, and recent logs.
- Supports camera, rectified image processing, and xArm independently.
- Detects externally running ROS topics/services but does not take ownership of
  those external processes.

`SessionManager`

- Creates independent session directories.
- Initializes CSV files from existing templates.
- Reads and writes pick/place pairs.
- Handles same-label overwrite behavior.
- Writes operation logs with old and new values.

`ImageStream`

- Subscribes to the configured image topic.
- Caches the latest frame.
- Serves JPEG previews to the browser.
- Saves the current frame when the user confirms capture.

`PickExtractor`

- Reuses the existing orange-square top-face extraction logic currently in
  `bd_square_center_extract`.
- Should be refactored into reusable functions instead of shelling out to the
  executable.
- Produces detection data, debug image, formal mask, top-face mask, and updated
  pick CSV rows.

`RobotMotionController`

- Reads `/xarm/xarm_states`.
- Calls `/xarm/move_line`.
- Moves selected points only at safe height by default.
- Applies jog distance and cumulative-distance limits.
- Refuses motion if xArm feedback is missing or stale.

`FitService`

- Refactors `bd_planar_fit` logic into reusable code.
- Returns structured fit results: model, coefficients, training RMS, max error,
  leave-one-out RMS, and per-point residuals.
- Defaults: pick uses homography, place uses affine.
- Allows affine/homography comparison.

`ConfigWriter`

- Updates only `calibration.pick_transform` or
  `calibration.place_transform` in `config/app.yaml`.
- Preserves unrelated fields and comments as much as practical.
- Writes a backup before replacement.
- Reloads config with `LoadConfig` after writing and restores backup if
  validation fails.

### Frontend

The UI is a single-page workbench:

```text
top status bar
left: device and robot controls
right: image preview and calibration workspace
bottom: logs and errors
```

The page should feel like an operational tool: dense, stable, readable, and
state-driven. It should not use a landing page, marketing layout, or decorative
visuals.

## Directory Layout

Pick and place sessions are separate. This prevents accidental coupling when
only one side is recalibrated.

```text
letbe/bd/runtime/bd_rect/
  pick_session_YYYYMMDD_HHMMSS/
    frames/
      round_01.png
      round_01_debug.png
      round_01_mask.png
      round_01_topface.png
      round_02.png
      round_02_debug.png
      round_02_mask.png
      round_02_topface.png
    pick_pairs.csv
    extraction_report.json
    fit_report.json
    operation_log.jsonl

  place_session_YYYYMMDD_HHMMSS/
    place_pairs.csv
    fit_report.json
    operation_log.jsonl
```

The UI keeps separate "current pick session" and "current place session" state.
Creating one does not alter the other.

## UI Details

### Top Status Bar

Always show:

- ROS master status.
- Current pick session.
- Current place session.
- Camera process state.
- Rectified process state.
- xArm process state.
- Image topic.
- Latest TCP pose.
- Selected calibration point.

Use color only for status:

- Gray: stopped or unknown.
- Blue: starting or stopping.
- Green: running or healthy.
- Red: failed or unsafe.

### Camera Section

Editable fields:

- `color_exposure`, default `20`.
- `color_gain`, default `20`.

Fixed displayed launch values:

- `color_width=1280`
- `color_height=720`
- `color_fps=30`
- `color_mirror=false`
- `color_flip=false`
- `color_powerline_freq=50hz`
- `enable_color_auto_exposure=false`
- `enable_color_auto_white_balance=true`

Buttons:

- Start camera.
- Stop camera.
- Start rectified.
- Stop rectified.
- Check image topic.

Changing geometry-affecting parameters is intentionally not supported in the
first UI. If the operator changes resolution, mirror, flip, rotation, image
topic, camera position, or physical work area outside this UI, `pick_transform`
must be recalibrated.

### Robot Section

Fields:

- xArm IP, empty public default.
- Safe height `safe_z`.
- Jog step distance.
- Max cumulative jog distance while holding or repeatedly pressing.

Buttons:

- Start xArm.
- Stop xArm.
- Move selected point to safe height.
- Jog X+/X-/Y+/Y-/Z+/Z-.
- Reset jog accumulator.
- Return to safe height.

Rules:

- Jog controls are disabled without fresh xArm state.
- Pre-move is disabled without a selected valid point.
- Jog accumulation exceeding the configured max disables jog until reset.
- The first version does not descend to final Z by default.

### Image Preview

The preview shows the live rectified image. During pick capture preview, overlay:

- Orange square candidate rectangles.
- Top-face refined rectangles.
- Center cross.
- Label text.
- Extraction count and expected count.

The user must enter capture mode first. Saving occurs only on Enter or the
"save current frame" button.

### Pick Calibration Tab

Controls:

- Create pick calibration directory.
- Round selector.
- Start label.
- Point count.
- HSV top-face refinement toggle.
- HSV parameter panel.
- Start preview.
- Save current frame.
- Move selected point to safe height.
- Write current TCP pose.
- Fit pick transform.
- Write pick transform to config.

Default HSV/top-face parameters match existing documentation and code defaults:

- `center_mode=top-face`
- `fallback_to_rect=false`
- `top_method=relative`
- `roi_expand=10`
- `top_v_percentile=65`
- `top_v_offset=5`
- `top_s_min=20`
- `top_s_max=255`
- `top_h_min=-1`
- `top_h_max=-1`
- `top_open_size=3`
- `top_close_size=7`
- `top_area_ratio_min=0.35`
- `top_area_ratio_max=1.05`
- `top_ratio_min=0.60`
- `top_ratio_max=1.60`

Point table columns:

- Label.
- Pixel u/v.
- Old-transform predicted X/Y.
- Predicted Z, display only.
- Robot X/Y/Z.
- Pose freshness flag.
- Fit residual after fitting.
- Status.

### Place Calibration Tab

Controls:

- Create place calibration directory.
- Initialize default 9-point template.
- Add or edit board-local coordinate rows.
- Move selected board point to safe height.
- Write current TCP pose.
- Fit place transform.
- Write place transform to config.

Default template:

```text
p01: 0,0
p02: 0,4
p03: 0,9
p04: 7,0
p05: 7,4
p06: 7,9
p07: 13,0
p08: 13,4
p09: 13,9
```

The table must accept decimal board coordinates such as `.5`, because stable
placement references can use half-cell centers.

### Fit Results Tab

For each fitted transform, display:

- Selected model.
- Effective point count.
- Training RMS.
- Training max.
- Leave-one-out RMS.
- Coefficients.
- Old matrix.
- New matrix.
- Per-label residual table.
- Backup path after config write.

Writing config is disabled until a successful fit exists.

### Logs Panel

Show logs from:

- Process output.
- Calibration operations.
- Safety checks and errors.

Each entry includes timestamp, source, level, and message. Errors must persist
in the log panel; they should not be only transient popups.

## Workflows

### Start Devices

1. Operator sets exposure/gain.
2. Clicks start camera.
3. Clicks start rectified.
4. Sets robot IP.
5. Clicks start xArm.
6. UI verifies image topic and `/xarm/xarm_states`.

If a topic or service exists from an external process, UI shows it as externally
available but does not stop it later.

### Pick Calibration

1. Create pick session.
2. Configure capture round, start label, point count, and HSV settings.
3. Start preview.
4. Press Enter or click save.
5. Backend saves frame and extracted pixel centers.
6. Select a label.
7. Move to old-transform predicted point at safe height.
8. Jog or use official xArm controls to align.
9. Write current pose.
10. Repeat until enough valid points exist.
11. Fit pick transform.
12. Inspect residuals.
13. Write to config if acceptable.

If a round is recaptured, matching labels keep their existing robot pose but are
marked as "pixel updated, pose needs review".

### Place Calibration

1. Create place session.
2. Initialize default 9-point template or edit coordinates.
3. Select a label.
4. Move to old-transform predicted point at safe height.
5. Jog or use official xArm controls to align.
6. Write current pose.
7. Repeat for all desired points.
8. Fit place transform.
9. Inspect residuals.
10. Write to config if acceptable.

## HTTP and WebSocket API

Responses use:

```json
{
  "ok": true,
  "message": "human readable summary",
  "data": {},
  "error_code": ""
}
```

State:

```text
GET /api/status
GET /api/logs
GET /api/session
```

Process control:

```text
POST /api/process/camera/start
POST /api/process/camera/stop
POST /api/process/rectified/start
POST /api/process/rectified/stop
POST /api/process/xarm/start
POST /api/process/xarm/stop
```

Image and pick capture:

```text
GET /api/image/latest.jpg
GET /api/image/debug.jpg
POST /api/pick/preview/start
POST /api/pick/capture
```

Sessions and pairs:

```text
POST /api/session/pick/create
POST /api/session/place/create
GET /api/selection
POST /api/selection/set
POST /api/place/init-template
GET /api/pairs/pick
GET /api/pairs/place
POST /api/pairs/place/upsert-source
```

Robot motion:

```text
POST /api/robot/move-selected
POST /api/robot/jog
POST /api/robot/write-current-pose
POST /api/robot/reset-jog-accumulator
```

Fit and config:

```text
POST /api/fit/pick
POST /api/fit/place
POST /api/config/write-transform
```

Status push:

```text
GET /ws/status
```

The WebSocket stream pushes process state, latest logs, latest TCP pose, current
sessions, selected point, and frame timestamp.

Mutating requests that target calibration data or robot movement include the
expected area (`pick` or `place`), session id, and label. The backend rejects the
request if the browser is acting on a stale session, stale selection, or a label
that no longer has the required pixel or board coordinate data.

## Safety and Error Handling

Buttons are enabled only when their prerequisites are satisfied:

- No matching session: capture, write pose, fit, and config write are disabled.
- No image frame: capture is disabled.
- Pick label without pixel: pick pre-move is disabled.
- Missing xArm feedback: motion and write pose are disabled.
- Not enough valid points: fit is disabled.
- Fit failed: config write is disabled.

After recapturing pixels, editing place coordinates, or overwriting a robot pose,
the previous fit result becomes stale and config write is disabled until fitting
runs again.

Every robot motion request checks:

- xArm service availability.
- Fresh TCP feedback.
- Valid selected point.
- Finite target coordinates.
- Safe height.
- Jog accumulation limit.
- `/xarm/move_line` return code.

Every file write uses a safe write pattern:

1. Write a temporary file.
2. Flush and close it.
3. Rename it over the target.
4. Log the operation.

Every overwrite logs old and new values.

Config write:

1. Back up `config/app.yaml`.
2. Replace only the selected transform block.
3. Reload with `LoadConfig`.
4. Restore backup if validation fails.
5. Log backup path and new coefficients.

## Verification Plan

Automated or offline tests:

- CSV read/write preserves rows and overwrites same-label columns correctly.
- Pick session creation creates all required directories and files.
- Place session creation creates the default template correctly.
- Existing `bd1/pick_pairs.csv` produces fit values consistent with current
  command-line `bd_planar_fit`.
- Existing `bd_rect/place_pairs.csv` produces fit values consistent with current
  command-line `bd_planar_fit`.
- Config writer changes only the target transform and passes `LoadConfig`.
- API status returns correct disabled states for no session, no image, and no
  xArm feedback.
- Process manager does not duplicate a running process and stops only owned PIDs.

Manual acceptance:

1. Start camera, rectified, and xArm from the UI.
2. Create a pick session.
3. Capture a pick round and confirm pixels, debug image, mask, and top-face mask.
4. Select a pick point, move to safe height, jog, and write pose.
5. Recapture the same pick round and confirm pose review warning.
6. Fit pick and inspect residuals.
7. Create a place session.
8. Confirm the default 9-point template.
9. Select a place point, move to safe height, jog, and write pose.
10. Fit place and inspect residuals.
11. Write pick or place transform to config.
12. Reload existing `camera_to_arm_test` or `tray_to_arm_test` and verify the new
    matrix is active.

## Risks and Mitigations

HTTP server dependency:

- Prefer a small header-only HTTP server such as `cpp-httplib` under
  `letbe/third_party/`.
- Keep backend logic separate from HTTP handlers so the server can be replaced
  later if needed.

YAML preservation:

- Direct structured YAML dumping may destroy comments.
- Use targeted block replacement for transform sections.
- Validate by reloading config.

Robot safety:

- Default all pre-move actions to safe height only.
- Disable movement without fresh xArm state.
- Keep complete `move_once` and suction outside this UI.

Process ownership:

- Stop only PIDs created by the UI.
- Detect but do not kill externally started camera or xArm processes.

Operator confusion:

- Show current pick and place sessions separately at all times.
- Log every overwrite.
- Mark robot pose as needing review after recapturing the corresponding pixel.

## Launch Entry

Add:

```text
letbe/launch/calibration_ui.launch
```

Expected operator flow:

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

The node prints the local URL, for example:

```text
http://localhost:8088
```

The exact port can be a launch arg, defaulting to a fixed value unless occupied.
