const $ = (id) => document.getElementById(id);
const maxTopFaceRoiExpandPx = 4096;
const ROBOT_IP_KEY = "letbe.robot_ip";

const runApp = {
  status: null,
  runStatus: null,
  config: null,
  advancedOrder: [],
  advancedColors: [],
  safetyPolicy: { formal_run_requires_safety: true },
};

const numericFieldBounds = Object.freeze({
  "vision/top_face_refine/roi_expand_px": [0, maxTopFaceRoiExpandPx],
  "vision/top_face_refine/hist_h_bins": [1, 180],
  "vision/top_face_refine/hist_s_bins": [1, 256],
  "j6_control/center_deg": [-360, 360],
  "j6_control/planning_limit_deg": [0.01, 359.99],
  "j6_control/hard_limit_deg": [0.01, 360],
  "j6_control/prediction_margin_deg": [0.01, 360],
  "j6_control/unwind_target_deg": [-360, 360],
  "j6_control/unwind_speed_deg_s": [20, 120],
  "j6_control/unwind_acc_deg_s2": [0.01, 10000],
  "j6_control/unwind_tolerance_deg": [0.01, 180],
  "j6_control/unwind_timeout_sec": [0.1, 300],
  "j6_control/feedback_timeout_sec": [0.01, 60],
  "j6_control/cartesian_sample_translation_mm": [0.1, 1000],
  "j6_control/cartesian_sample_rotation_deg": [0.1, 180],
  "transfer_motion/joint_speed_deg_s": [0.01, 360],
  "transfer_motion/joint_acc_deg_s2": [0.01, 10000],
  "transfer_motion/joint_tolerance_deg": [0.01, 180],
  "transfer_motion/timeout_sec": [0.1, 300],
  "transfer_motion/max_joint_jump_deg": [0.01, 360],
});

const colorClass = {
  RED: "red",
  BROWN: "brown",
  YELLOW: "yellow",
  PURPLE: "purple",
  GREEN: "green",
  BLUE: "blue",
  ORANGE: "orange",
};

function enc(params) {
  const body = new URLSearchParams();
  Object.entries(params).forEach(([key, value]) => {
    if (value !== undefined && value !== null) body.set(key, String(value));
  });
  return body;
}

async function getJson(path) {
  const res = await fetch(path, { cache: "no-store" });
  const json = await res.json();
  if (!json.ok) throw new Error(json.message || path);
  return json.data;
}

async function post(path, params = {}) {
  const res = await fetch(path, {
    method: "POST",
    headers: { "Content-Type": "application/x-www-form-urlencoded" },
    body: enc(params),
  });
  const json = await res.json();
  if (!json.ok) throw new Error(json.message || path);
  return json.data;
}

function toast(message, level = "info") {
  const logs = $("logs");
  const line = document.createElement("div");
  line.className = `log-line ${level}`;
  line.textContent = `${new Date().toLocaleTimeString()} ui ${level} ${message}`;
  logs.prepend(line);
}

function setPill(el, label, running) {
  el.textContent = `${label}: ${running ? "running" : "stopped"}`;
  el.classList.toggle("running", !!running);
}

function executionApprovalRequired(
  continuityEnabled, transferEnabled, transferMode) {
  return !!continuityEnabled
    || (!!transferEnabled && transferMode === "joint_ik");
}

function effectiveExecutionApprovalRequired(
  runtimeRunning, runtimeRequired, formRequired) {
  return runtimeRunning ? !!runtimeRequired : !!formRequired;
}

function executionApprovalView(manualRequired, runtimeRunning, segment) {
  if (!manualRequired) {
    return { enabled: false, label: "当前模式预检后自动执行" };
  }
  if (!runtimeRunning) {
    return { enabled: false, label: "等待任务启动" };
  }
  if (segment === "awaiting_execution") {
    return { enabled: true, label: "开始执行" };
  }
  if (segment === "preflight_failed") {
    return { enabled: false, label: "预检失败，不能执行" };
  }
  if (segment === "execution_authorized") {
    return { enabled: false, label: "已授权，正在复核" };
  }
  if (["prepared", "unwind", "transfer", "pick", "place"]
      .includes(segment)) {
    return { enabled: false, label: "正在执行" };
  }
  return { enabled: false, label: "等待整轮预检" };
}

function colorLabel(token) {
  const item = runApp.advancedColors.find((entry) => entry.token === token);
  return item ? item.label : token;
}

function syncCameraInputs(defaults, resetUserEdited = false) {
  const pairs = [
    [$("colorExposure"), defaults && defaults.color_exposure],
    [$("colorGain"), defaults && defaults.color_gain],
  ];
  pairs.forEach(([input, value]) => {
    if (resetUserEdited) delete input.dataset.userEdited;
    if (!input.dataset.userEdited && value !== undefined && value !== null) {
      input.value = String(value);
    }
  });
}

function renderStatus() {
  if (!runApp.status || !runApp.runStatus) return;
  const s = runApp.status;
  const r = runApp.runStatus;
  setPill($("cameraStatus"), "camera", s.processes.camera.running);
  setPill($("rectifiedStatus"), "rectified", s.processes.rectified.running);
  const connectionState = s.robot.connection_state || "stopped";
  setPill($("xarmStatus"), `xArm ${connectionState}`,
          connectionState === "ready");
  setPill($("runtimeStatus"), "runtime", r.runtime.running);

  const robotIp = $("robotIp");
  if (!robotIp.dataset.userEdited && !robotIp.value && r.defaults.robot_ip) {
    robotIp.value = r.defaults.robot_ip;
  }
  syncCameraInputs(r.defaults);
  $("configStatus").textContent = `config: ${r.config_path || "-"}`;
  $("poseText").textContent = s.robot.has_pose
    ? `pose: ${s.robot.pose.map((v) => Number(v).toFixed(2)).join(", ")} age=${Number(s.robot.pose_age_sec).toFixed(2)}s`
    : "pose: -";
  $("runtimeText").textContent = r.runtime.running
    ? `运行中 pid=${r.runtime.pid}`
    : "未运行";
  renderPlacementSource();
  renderRobotSafety();
  updateFormalRunAvailability();
  updateExecutionApprovalButton();
}

function renderRobotSafety() {
  const robot = runApp.status && runApp.status.robot;
  const state = runApp.status && runApp.status.runtime_state;
  if (!robot || !state) return;

  const confirmed = state.connection_state === "ready"
    && state.calibration_confirmed;
  const calibration = $("calibrationState");
  calibration.textContent = confirmed
    ? `标定已确认：${state.requested_ip}`
    : state.connection_state === "ready"
      ? `已连接 ${state.requested_ip}，请确认标定`
      : "机械臂未就绪，标定确认无效";
  calibration.classList.toggle("warning", !confirmed);
  $("confirmCalibration").disabled = state.connection_state !== "ready";

  $("currentJ6").textContent = state.robot_state_available
    ? `${Number(state.j6_deg).toFixed(1)}°`
    : "-";
  $("j6Limits").textContent =
    `±${Number(state.planning_limit_deg).toFixed(0)}° / ±${Number(state.hard_limit_deg).toFixed(0)}°`;
  $("j6Margin").textContent = state.robot_state_available
    ? `${Number(state.margin_to_planning_deg).toFixed(1)}°`
    : "-";
  $("motionStep").textContent = state.segment
    ? String(state.step_index + 1)
    : "-";
  $("motionSegment").textContent = state.segment || "-";
  $("carryingState").textContent = state.carrying ? "是（吸盘保持）" : "否";
  $("equivalentAngle").textContent =
    `${Number(state.selected_equivalent_deg || 0).toFixed(1)}°`;
  $("unwindState").textContent = state.planned_unwind
    ? (state.unwind_reason || "已计划")
    : "无";
  $("transferMode").textContent = state.transfer_mode || "cartesian";
  $("motionError").textContent = state.last_error_code || "none";

  const continuity = $("continuityPlanState");
  const master = fieldInput("j6_control/continuity_enabled");
  if (continuity) {
    if (master && !master.checked) {
      continuity.textContent = "连续角已关闭（硬限位保护开启）";
    } else if (["preflight", "preflight_complete", "preflight_failed"]
        .includes(state.segment)) {
      continuity.textContent = state.message || state.segment;
    } else {
      continuity.textContent = "已开启，等待整轮预检";
    }
  }

  const panel = $("j6SafetyPanel");
  panel.classList.toggle("error", !!state.hard_limit_reached);
  panel.classList.toggle("warning",
    !state.hard_limit_reached && !!state.planning_limit_near);
}

function fieldInput(path) {
  return document.querySelector(`[data-path="${path}"]`);
}

function updateContinuityControls() {
  const master = fieldInput("j6_control/continuity_enabled");
  const dependentPaths = [
    "j6_control/auto_unwind_enabled",
    "j6_control/unwind_target_deg",
    "j6_control/unwind_speed_deg_s",
    "j6_control/unwind_acc_deg_s2",
    "j6_control/unwind_tolerance_deg",
    "j6_control/unwind_timeout_sec",
  ];
  dependentPaths.forEach((path) => {
    const input = fieldInput(path);
    if (input) input.disabled = !!master && !master.checked;
  });
  renderRobotSafety();
  updateExecutionApprovalButton();
}

function manualApprovalConfigured() {
  const continuity = fieldInput("j6_control/continuity_enabled");
  const transfer = fieldInput("transfer_motion/enabled");
  const transferMode = fieldInput("transfer_motion/mode");
  return executionApprovalRequired(
    continuity && continuity.checked,
    transfer && transfer.checked,
    transferMode ? transferMode.value : "cartesian");
}

function updateExecutionApprovalButton() {
  const button = $("authorizeExecution");
  if (!button) return;
  const runtimeRunning = !!(
    runApp.runStatus && runApp.runStatus.runtime.running);
  const state = runApp.status && runApp.status.runtime_state;
  const view = executionApprovalView(
    effectiveExecutionApprovalRequired(
      runtimeRunning,
      runApp.runStatus
        && runApp.runStatus.manual_execution_approval_required,
      manualApprovalConfigured()),
    runtimeRunning,
    state ? state.segment : "");
  button.disabled = !view.enabled;
  button.textContent = view.label;
  $("executionApprovalHint").textContent = view.enabled
    ? "整轮预检已通过；点击后会再次复核机械臂状态"
    : view.label;
}

function updateFormalRunAvailability() {
  const safety = fieldInput("j6_control/safety_enabled");
  const requiresSafety = !!runApp.safetyPolicy.formal_run_requires_safety;
  const safetyBlocked = requiresSafety && safety && !safety.checked;
  const runtimeRunning = !!(
    runApp.runStatus && runApp.runStatus.runtime.running);
  [$('startRequired'), $('startAdvanced')].forEach((button) => {
    button.disabled = runtimeRunning || safetyBlocked;
    button.title = safetyBlocked
      ? "正式运行必须开启 J6 安全监控"
      : runtimeRunning ? "已有运行进程" : "";
  });
  const robotReady = !!(
    runApp.status && runApp.status.robot.connection_state === "ready");
  [$('homeRequired'), $('homeAdvanced')].forEach((button) => {
    button.disabled = runtimeRunning || !robotReady;
    button.title = runtimeRunning
      ? "运行流程活动时不能并发回零"
      : robotReady ? "调用机械臂 go_home" : "机械臂尚未就绪";
  });
  updateExecutionApprovalButton();
}

function renderPlacementSource() {
  const enabled = $("useVisualTray").checked;
  $("placementSourceState").textContent = enabled
    ? "当前：视觉识别托盘"
    : "当前：静态放置标定";
  $("visualTrayWarning").hidden = !enabled;
  $("useVisualTray").disabled = !!(
    runApp.runStatus && runApp.runStatus.runtime.running);
}

function fieldValueToText(field) {
  if (field.value === null || field.value === undefined) return "";
  if (Array.isArray(field.value)) return field.value.join(", ");
  if (field.type === "bool") return field.value ? "true" : "false";
  return String(field.value);
}

function createFieldInput(field) {
  let input;
  if (field.options && field.options.length) {
    input = document.createElement("select");
    field.options.forEach((option) => {
      const item = document.createElement("option");
      item.value = option;
      item.textContent = option;
      input.appendChild(item);
    });
    input.value = fieldValueToText(field);
  } else if (field.type === "bool") {
    input = document.createElement("input");
    input.type = "checkbox";
    input.checked = !!field.value;
  } else if (field.type === "int" || field.type === "double") {
    input = document.createElement("input");
    input.type = "number";
    input.step = field.type === "int" ? "1" : "0.01";
    const bounds = numericFieldBounds[field.path];
    if (bounds) {
      input.min = String(bounds[0]);
      input.max = String(bounds[1]);
    }
    input.value = fieldValueToText(field);
  } else {
    input = document.createElement("input");
    input.type = "text";
    input.value = fieldValueToText(field);
  }
  input.dataset.path = field.path;
  input.dataset.type = field.type;
  return input;
}

function renderParams(data) {
  const root = $("paramsRoot");
  root.innerHTML = "";
  (data.groups || []).forEach((group) => {
    const details = document.createElement("details");
    details.className = "param-section";
    details.open = ["视觉基础", "J6 安全与连续角", "高位关节转运",
                    "运动执行", "Z 模型偏移"].includes(group.title)
      || group.title.startsWith("顶面");

    const summary = document.createElement("summary");
    summary.textContent = group.title;
    details.appendChild(summary);

    const grid = document.createElement("div");
    grid.className = "param-grid";
    (group.fields || []).forEach((field) => {
      const row = document.createElement("label");
      row.className = "param-row";

      const text = document.createElement("span");
      text.className = "param-label";
      text.textContent = `${field.label}（${field.path}）`;

      const input = createFieldInput(field);
      const help = document.createElement("span");
      help.className = "param-help";
      help.textContent = field.help || "";

      row.appendChild(text);
      row.appendChild(input);
      row.appendChild(help);

      if (field.model_type && field.coefficients) {
        const meta = document.createElement("span");
        meta.className = "param-meta";
        meta.textContent = `当前 Z 模型类型：${field.model_type}；现有系数：${field.coefficients.join(", ")}`;
        row.appendChild(meta);
      }
      grid.appendChild(row);
    });
    details.appendChild(grid);
    root.appendChild(details);
  });
}

function renderColorButtons() {
  const root = $("colorButtons");
  root.innerHTML = "";
  runApp.advancedColors.forEach((entry) => {
    const button = document.createElement("button");
    button.type = "button";
    button.className = `color-button ${colorClass[entry.token] || ""}`;
    button.textContent = `${entry.label} ${entry.token}`;
    button.onclick = () => {
      if (!runApp.advancedOrder.includes(entry.token)) {
        runApp.advancedOrder.push(entry.token);
      }
      renderAdvancedOrder();
    };
    root.appendChild(button);
  });
}

function renderAdvancedOrder() {
  const root = $("advancedOrder");
  root.innerHTML = "";
  if (!runApp.advancedOrder.length) {
    root.textContent = "颜色顺序为空";
    return;
  }
  runApp.advancedOrder.forEach((token, index) => {
    const chip = document.createElement("button");
    chip.type = "button";
    chip.className = `order-chip ${colorClass[token] || ""}`;
    chip.textContent = `${index + 1}. ${colorLabel(token)} ${token}`;
    chip.title = "点击删除这个颜色";
    chip.onclick = () => {
      runApp.advancedOrder.splice(index, 1);
      renderAdvancedOrder();
    };
    root.appendChild(chip);
  });
}

async function loadRunConfig() {
  const data = await getJson("/api/run/config");
  runApp.config = data;
  runApp.safetyPolicy = data.safety_policy || runApp.safetyPolicy;
  runApp.advancedColors = data.advanced_colors || [];
  $("useVisualTray").checked = !!(
    data.placement_source && data.placement_source.use_visual_tray);
  renderPlacementSource();
  renderParams(data);
  const safety = fieldInput("j6_control/safety_enabled");
  if (safety) safety.addEventListener("change", updateFormalRunAvailability);
  const continuity = fieldInput("j6_control/continuity_enabled");
  if (continuity) {
    continuity.addEventListener("change", updateContinuityControls);
  }
  [fieldInput("transfer_motion/enabled"),
   fieldInput("transfer_motion/mode")].forEach((input) => {
    if (input) input.addEventListener("change", updateExecutionApprovalButton);
  });
  updateContinuityControls();
  updateFormalRunAvailability();
  renderColorButtons();
  syncCameraInputs(data.camera_defaults, true);

  const defaults = data.advanced_defaults || {};
  if (Number(defaults.expected_total) > 0) {
    $("advancedTotal").value = defaults.expected_total;
  }
  runApp.advancedOrder = Array.isArray(defaults.color_order)
    ? defaults.color_order.slice()
    : [];
  renderAdvancedOrder();
}

function readFieldValue(input) {
  if (input.dataset.type === "bool") {
    return input.checked ? "true" : "false";
  }
  return input.value.trim();
}

function collectParams() {
  const params = {};
  document.querySelectorAll("[data-path]").forEach((input) => {
    params[input.dataset.path] = readFieldValue(input);
  });
  params["camera/color_exposure"] = $("colorExposure").value.trim();
  params["camera/color_gain"] = $("colorGain").value.trim();
  return params;
}

function numberParam(params, path, label) {
  const text = String(params[path] ?? "").trim();
  const value = Number(text);
  if (!text || !Number.isFinite(value)) {
    throw new Error(`${label}（${path}）必须是有限数字`);
  }
  return value;
}

function integerParam(params, path, label) {
  const value = numberParam(params, path, label);
  if (!Number.isInteger(value)) {
    throw new Error(`${label}（${path}）必须是整数`);
  }
  return value;
}

function validateRunParams(params, options = {}) {
  [
    ["camera/color_exposure", "曝光"],
    ["camera/color_gain", "增益"],
  ].forEach(([path, label]) => {
    if (numberParam(params, path, label) < 0) {
      throw new Error(`${label}（${path}）不能小于 0`);
    }
  });

  const positiveIntegers = [
    ["vision/top_face_refine/min_candidate_pixels", "候选最小像素数"],
    ["vision/top_face_refine/min_peak_pixels", "峰值最小像素数"],
  ];
  positiveIntegers.forEach(([path, label]) => {
    if (integerParam(params, path, label) < 1) {
      throw new Error(`${label}（${path}）必须是正整数`);
    }
  });

  [
    ["vision/top_face_refine/close_kernel", "close 核"],
    ["vision/top_face_refine/open_kernel", "open 核"],
  ].forEach(([path, label]) => {
    const value = integerParam(params, path, label);
    if (value < 1 || value % 2 === 0) {
      throw new Error(`${label}（${path}）必须是正奇数`);
    }
  });

  const roiExpand = integerParam(
    params, "vision/top_face_refine/roi_expand_px", "ROI 外扩像素");
  if (roiExpand < 0 || roiExpand > maxTopFaceRoiExpandPx) {
    throw new Error(`ROI 外扩像素（vision/top_face_refine/roi_expand_px）必须在 0 到 ${maxTopFaceRoiExpandPx} 之间`);
  }

  const boundedIntegers = [
    ["vision/top_face_refine/hist_h_bins", "H 直方图分箱", 1, 180],
    ["vision/top_face_refine/hist_s_bins", "S 直方图分箱", 1, 256],
    ["vision/top_face_refine/highlight_v_max", "高光 V 上限", 1, 255],
    ["vision/top_face_refine/red_h_radius", "RED H 半径", 0, 179],
    ["vision/top_face_refine/default_h_radius", "默认 H 半径", 0, 179],
    ["vision/top_face_refine/red_s_radius", "RED S 半径", 0, 255],
    ["vision/top_face_refine/default_s_radius", "默认 S 半径", 0, 255],
    ["vision/top_face_refine/v_lower_radius", "V 向下半径", 0, 255],
    ["vision/top_face_refine/v_upper_radius", "V 向上半径", 0, 255],
  ];
  boundedIntegers.forEach(([path, label, min, max]) => {
    const value = integerParam(params, path, label);
    if (value < min || value > max) {
      throw new Error(`${label}（${path}）必须在 ${min} 到 ${max} 之间`);
    }
  });

  [
    ["vision/top_face_refine/min_peak_ratio", "峰值最小占比"],
    ["vision/top_face_refine/min_largest_component_ratio", "最大连通域最小占比"],
    ["vision/top_face_refine/max_second_component_ratio", "第二连通域最大占比"],
  ].forEach(([path, label]) => {
    const value = numberParam(params, path, label);
    if (value < 0 || value > 1) {
      throw new Error(`${label}（${path}）必须在 0 到 1 之间`);
    }
  });

  const centerShift = numberParam(
    params,
    "vision/top_face_refine/max_center_shift_short_side_ratio",
    "中心偏移短边比例上限");
  if (centerShift <= 0) {
    throw new Error("中心偏移短边比例上限（vision/top_face_refine/max_center_shift_short_side_ratio）必须大于 0");
  }

  ["square", "coded", "line"].forEach((profile) => {
    const minPath = `vision/top_face_refine/${profile}_area_ratio_min`;
    const maxPath = `vision/top_face_refine/${profile}_area_ratio_max`;
    const labels = { square: "方块", coded: "编码块", line: "长条" };
    const min = numberParam(params, minPath, `${labels[profile]}面积比例下限`);
    const max = numberParam(params, maxPath, `${labels[profile]}面积比例上限`);
    if (min <= 0) {
      throw new Error(`${labels[profile]}面积比例下限（${minPath}）必须大于 0`);
    }
    if (min > max) {
      throw new Error(`${labels[profile]}面积比例下限不能大于上限（${minPath} / ${maxPath}）`);
    }
  });

  if (params["vision/top_face_refine/required"] === "true"
      && params["vision/top_face_refine/enabled"] !== "true") {
    throw new Error("精修结果必须有效时，必须同时启用顶面精修");
  }
  if (options.formalRun
      && (params["vision/top_face_refine/enabled"] !== "true"
          || params["vision/top_face_refine/required"] !== "true")) {
    throw new Error("正式必选/进阶运行必须同时启用顶面精修并要求精修结果有效");
  }
  const minColors = integerParam(
    params, "required_strategy/min_colors_per_row", "每行颜色达标数");
  if (minColors < 1 || minColors > 7) {
    throw new Error("每行颜色达标数（required_strategy/min_colors_per_row）必须是 1 到 7 的整数");
  }
  const planningLimit = numberParam(
    params, "j6_control/planning_limit_deg", "J6 规划限位");
  const hardLimit = numberParam(
    params, "j6_control/hard_limit_deg", "J6 硬限位");
  const margin = numberParam(
    params, "j6_control/prediction_margin_deg", "J6 预测余量");
  const center = numberParam(params, "j6_control/center_deg", "J6 中心角");
  const unwindTarget = numberParam(
    params, "j6_control/unwind_target_deg", "J6 解缠目标角");
  if (!(planningLimit > 0 && planningLimit < hardLimit && hardLimit <= 360)) {
    throw new Error("J6 限位必须满足 0 < 规划限位 < 硬限位 ≤ 360°");
  }
  if (!(margin > 0 && margin <= hardLimit - planningLimit)) {
    throw new Error("J6 预测余量必须大于 0，且不能超过硬限位与规划限位之差");
  }
  if (Math.abs(unwindTarget - center) >= planningLimit) {
    throw new Error("J6 解缠目标必须严格位于规划范围内");
  }
  const unwindSpeed = numberParam(
    params, "j6_control/unwind_speed_deg_s", "J6 解缠速度");
  if (unwindSpeed < 20 || unwindSpeed > 120) {
    throw new Error("J6 解缠速度必须在 20–120°/s 范围内");
  }
  [
    ["j6_control/unwind_acc_deg_s2", "J6 解缠加速度"],
    ["j6_control/unwind_tolerance_deg", "J6 解缠容差"],
    ["j6_control/unwind_timeout_sec", "J6 解缠超时"],
    ["j6_control/feedback_timeout_sec", "J6 反馈超时"],
    ["j6_control/cartesian_sample_translation_mm", "笛卡尔采样距离"],
    ["j6_control/cartesian_sample_rotation_deg", "笛卡尔采样角度"],
    ["transfer_motion/joint_speed_deg_s", "关节转运速度"],
    ["transfer_motion/joint_acc_deg_s2", "关节转运加速度"],
    ["transfer_motion/joint_tolerance_deg", "关节转运容差"],
    ["transfer_motion/timeout_sec", "关节转运超时"],
    ["transfer_motion/max_joint_jump_deg", "IK 分支最大跳变"],
  ].forEach(([path, label]) => {
    if (numberParam(params, path, label) <= 0) {
      throw new Error(`${label}（${path}）必须大于 0`);
    }
  });
  if (!["cartesian", "joint_ik"].includes(params["transfer_motion/mode"])) {
    throw new Error("高位转运模式只能是 cartesian 或 joint_ik");
  }
  if (options.formalRun
      && runApp.safetyPolicy.formal_run_requires_safety
      && params["j6_control/safety_enabled"] !== "true") {
    throw new Error("正式运行必须开启 J6 安全监控");
  }
  return params;
}

function advancedCsv() {
  return runApp.advancedOrder.join(",");
}

function validateAdvanced() {
  const total = Number($("advancedTotal").value);
  if (!Number.isInteger(total) || total < 1 || total > 35) {
    throw new Error("进阶目标数量必须是 1 到 35 的整数");
  }
  if (!runApp.advancedOrder.length) {
    throw new Error("进阶颜色顺序不能为空");
  }
}

async function saveConfigOnly() {
  const params = collectParams();
  validateRunParams(params);
  const data = await post("/api/run/config/save", params);
  const nextRun = runApp.runStatus && runApp.runStatus.runtime.running;
  toast(nextRun
    ? `参数已保存，当前运行不变，下次启动生效；备份: ${data.backup_path}`
    : `参数已保存，备份: ${data.backup_path}`);
  await loadRunConfig();
}

async function safeAction(fn, options = {}) {
  try {
    await fn();
    await poll();
    if (options.reloadConfig) {
      await loadRunConfig();
    }
  } catch (e) {
    toast(e.message, "error");
  }
}

async function poll() {
  try {
    const [status, runStatus] = await Promise.all([
      getJson("/api/status"),
      getJson("/api/run/status"),
    ]);
    runApp.status = status;
    runApp.runStatus = runStatus;
    renderStatus();
    await loadLogs();
  } catch (e) {
    toast(e.message, "error");
  }
}

async function loadLogs() {
  const data = await getJson("/api/logs");
  $("logs").innerHTML = "";
  (data.logs || []).slice(-80).reverse().forEach((entry) => {
    const line = document.createElement("div");
    line.className = `log-line ${entry.level}`;
    line.textContent = `${entry.time} ${entry.source} ${entry.level} ${entry.message}`;
    $("logs").appendChild(line);
  });
}

function refreshImages() {
  const t = Date.now();
  $("liveImage").src = `/api/image/latest.jpg?t=${t}`;
  $("debugImage").src = `/api/image/debug.jpg?t=${t}`;
}

function bind() {
  $("useVisualTray").addEventListener("change", renderPlacementSource);
  $("robotIp").addEventListener("input", () => {
    $("robotIp").dataset.userEdited = "1";
  });
  $("robotIp").addEventListener("change", () => {
    localStorage.setItem(ROBOT_IP_KEY, $("robotIp").value.trim());
  });
  [$("colorExposure"), $("colorGain")].forEach((input) => {
    input.addEventListener("input", () => {
      input.dataset.userEdited = "1";
    });
  });

  $("startCamera").onclick = () => safeAction(async () => {
    const params = collectParams();
    validateRunParams(params);
    await post("/api/process/camera/start", {
      color_exposure: params["camera/color_exposure"],
      color_gain: params["camera/color_gain"],
    });
    toast(`相机已启动 exposure=${$("colorExposure").value} gain=${$("colorGain").value}`);
  });
  $("stopCamera").onclick = () => safeAction(async () => {
    await post("/api/process/camera/stop");
    toast("相机已停止");
  });
  $("startRectified").onclick = () => safeAction(async () => {
    await post("/api/process/rectified/start");
    toast("去畸变图已启动");
  });
  $("stopRectified").onclick = () => safeAction(async () => {
    await post("/api/process/rectified/stop");
    toast("去畸变图已停止");
  });
  $("startXarm").onclick = () => safeAction(async () => {
    const data = await post("/api/process/xarm/start", {
      ip: $("robotIp").value.trim(),
    });
    toast(`xArm 已连接 IP ${data.ip}`);
  });
  $("stopXarm").onclick = () => safeAction(async () => {
    await post("/api/process/xarm/stop");
    toast("xArm 已停止");
  });
  $("confirmCalibration").onclick = () => safeAction(async () => {
    const data = await post("/api/robot/confirm-calibration");
    toast(`已确认当前标定适用于 ${data.ip}`);
  });
  $("moveStandby").onclick = () => safeAction(async () => {
    const data = await post("/api/robot/move-standby");
    toast(`已回到拍照位姿: ${data.target.map((v) => Number(v).toFixed(2)).join(", ")}`);
  });
  const goHome = () => safeAction(async () => {
    await post("/api/robot/go-home");
    toast("机械臂已回零");
  });
  $("homeRequired").onclick = goHome;
  $("homeAdvanced").onclick = goHome;
  $("authorizeExecution").onclick = () => safeAction(async () => {
    $("authorizeExecution").disabled = true;
    $("authorizeExecution").textContent = "正在授权…";
    await post("/api/run/execute");
    toast("已授权规划器开始执行");
  });

  $("reloadConfig").onclick = () => safeAction(async () => {
    await loadRunConfig();
    toast("参数已重新读取");
  }, { reloadConfig: false });
  $("saveConfig").onclick = () => safeAction(saveConfigOnly, { reloadConfig: false });

  $("startRequired").onclick = () => safeAction(async () => {
    const params = collectParams();
    validateRunParams(params, { formalRun: true });
    const data = await post("/api/run/required/start", params);
    syncCameraInputs({
      color_exposure: params["camera/color_exposure"],
      color_gain: params["camera/color_gain"],
    }, true);
    toast(`必选任务已启动，备份: ${data.backup_path}`);
  });

  $("startAdvanced").onclick = () => safeAction(async () => {
    validateAdvanced();
    const params = collectParams();
    validateRunParams(params, { formalRun: true });
    params["execution/advanced_expected_total"] = $("advancedTotal").value;
    params["execution/advanced_color_order"] = advancedCsv();
    const data = await post("/api/run/advanced/start", params);
    syncCameraInputs({
      color_exposure: params["camera/color_exposure"],
      color_gain: params["camera/color_gain"],
    }, true);
    toast(`进阶任务已启动，备份: ${data.backup_path}`);
  });

  $("startVisionCheck").onclick = () => safeAction(async () => {
    const params = collectParams();
    validateRunParams(params);
    const data = await post("/api/run/vision-check/start", params);
    syncCameraInputs({
      color_exposure: params["camera/color_exposure"],
      color_gain: params["camera/color_gain"],
    }, true);
    toast(`视觉预检已启动，备份: ${data.backup_path}`);
  });
  $("stopRuntime").onclick = () => safeAction(async () => {
    await post("/api/run/stop");
    toast("运行进程已停止");
  });

  $("useRecommendedOrder").onclick = () => {
    runApp.advancedOrder = runApp.advancedColors.map((entry) => entry.token);
    renderAdvancedOrder();
  };
  $("deleteColor").onclick = () => {
    runApp.advancedOrder.pop();
    renderAdvancedOrder();
  };
  $("clearColors").onclick = () => {
    runApp.advancedOrder = [];
    renderAdvancedOrder();
  };
}

window.addEventListener("DOMContentLoaded", async () => {
  $("robotIp").value = localStorage.getItem(ROBOT_IP_KEY) || "";
  bind();
  try {
    await loadRunConfig();
  } catch (e) {
    toast(e.message, "error");
  }
  await poll();
  refreshImages();
  setInterval(poll, 1000);
  setInterval(refreshImages, 1200);
});

if (typeof module !== "undefined" && module.exports) {
  module.exports = {
    executionApprovalRequired,
    effectiveExecutionApprovalRequired,
    executionApprovalView,
  };
}
