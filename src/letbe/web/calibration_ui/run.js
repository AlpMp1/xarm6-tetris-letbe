const $ = (id) => document.getElementById(id);
const maxTopFaceRoiExpandPx = 4096;
const ROBOT_IP_KEY = "letbe.robot_ip";

const runApp = {
  status: null,
  runStatus: null,
  config: null,
  advancedOrder: [],
  advancedColors: [],
  labelmeDraft: null,
  labelmeResult: null,
  trayCornersDraft: null,
  manual: {
    annotations: [],
    activePoints: [],
  },
  safetyPolicy: { automatic_cartesian_fallback: true },
};

const numericFieldBounds = Object.freeze({
  "vision/top_face_refine/roi_expand_px": [0, maxTopFaceRoiExpandPx],
  "vision/top_face_refine/hist_h_bins": [1, 180],
  "vision/top_face_refine/hist_s_bins": [1, 256],
  "transfer_motion/preparation_ik_attempts": [1, 5],
  "transfer_motion/joint_speed_deg_s": [0.01, 120],
  "transfer_motion/joint_acc_deg_s2": [0.01, 10000],
  "transfer_motion/blend_radius_mm": [0, 25],
  "transfer_motion/timeout_sec": [0.1, 300],
  "transfer_motion/max_other_joint_jump_deg": [0.01, 360],
  "transfer_motion/max_j6_jump_deg": [0.01, 180],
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

const manualColorStroke = Object.freeze({
  RED: "#ef4444",
  YELLOW: "#eab308",
  GREEN: "#22c55e",
  BLUE: "#3b82f6",
  ORANGE: "#f97316",
  PURPLE: "#a855f7",
  BROWN: "#92400e",
});

function manualPolygonGeometry(points) {
  if (!Array.isArray(points) || points.length < 3) {
    throw new Error("顶面 polygon 至少需要 3 个点");
  }
  let twiceArea = 0;
  let cx = 0;
  let cy = 0;
  for (let i = 0; i < points.length; ++i) {
    const a = points[i];
    const b = points[(i + 1) % points.length];
    const cross = a.x * b.y - b.x * a.y;
    twiceArea += cross;
    cx += (a.x + b.x) * cross;
    cy += (a.y + b.y) * cross;
  }
  const signedArea = twiceArea / 2;
  if (Math.abs(twiceArea) > 1e-9) {
    cx /= 3 * twiceArea;
    cy /= 3 * twiceArea;
  } else {
    cx = points.reduce((sum, point) => sum + point.x, 0) / points.length;
    cy = points.reduce((sum, point) => sum + point.y, 0) / points.length;
  }

  const meanX = points.reduce((sum, point) => sum + point.x, 0) / points.length;
  const meanY = points.reduce((sum, point) => sum + point.y, 0) / points.length;
  let sxx = 0;
  let syy = 0;
  let sxy = 0;
  points.forEach((point) => {
    const dx = point.x - meanX;
    const dy = point.y - meanY;
    sxx += dx * dx;
    syy += dy * dy;
    sxy += dx * dy;
  });
  let yaw = 0.5 * Math.atan2(2 * sxy, sxx - syy) * 180 / Math.PI;
  while (yaw < 0) yaw += 180;
  while (yaw >= 180) yaw -= 180;
  return {
    center_x: cx,
    center_y: cy,
    area_px: Math.abs(signedArea),
    yaw_deg: yaw,
  };
}

function buildManualLabelmePayload({
  imageWidth,
  imageHeight,
  imagePath,
  annotations,
}) {
  return {
    version: "5.0.1",
    flags: {},
    shapes: (annotations || []).map((annotation) => ({
      label: annotation.color,
      points: annotation.points.map((point) => [
        Number(point.x.toFixed(3)),
        Number(point.y.toFixed(3)),
      ]),
      group_id: null,
      description: "",
      shape_type: "polygon",
      flags: {},
      mask: null,
    })),
    imagePath,
    imageData: null,
    imageHeight,
    imageWidth,
  };
}

function labelmeDraftCommand(draft) {
  if (!draft || !draft.json_path) return "";
  return `labelme ${draft.json_path}`;
}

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

function executionApprovalRequired(transferEnabled) {
  return !!transferEnabled;
}

function effectiveExecutionApprovalRequired(
  runtimeRunning, runtimeRequired, formRequired) {
  return runtimeRunning ? !!runtimeRequired : !!formRequired;
}

function executionApprovalView(manualRequired, runtimeRunning, segment) {
  if (!manualRequired) {
    return { enabled: false, label: "Enter 后直接执行" };
  }
  if (!runtimeRunning) {
    return { enabled: false, label: "等待任务启动" };
  }
  if (segment === "awaiting_execution") {
    return { enabled: true, label: "开始执行" };
  }
  if (segment === "execution_state_failed") {
    return { enabled: false, label: "状态复核失败" };
  }
  if (segment === "execution_authorized") {
    return { enabled: false, label: "已授权，正在复核" };
  }
  if (["prepared", "transfer", "pick", "place", "executing"]
      .includes(segment)) {
    return { enabled: false, label: "正在执行" };
  }
  return { enabled: false, label: "等待高位转运准备" };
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
  $("motionStep").textContent = state.segment
    ? String(state.step_index + 1)
    : "-";
  $("motionSegment").textContent = state.segment || "-";
  $("carryingState").textContent = state.carrying ? "是（吸盘保持）" : "否";
  $("equivalentAngle").textContent =
    `${Number(state.selected_equivalent_deg || 0).toFixed(1)}°`;
  $("transferMode").textContent =
    state.transfer_mode || "cartesian_fallback";
  $("motionError").textContent = state.last_error_code || "none";
  $("transferPlanState").textContent = state.message || "-";
}

function fieldInput(path) {
  return document.querySelector(`[data-path="${path}"]`);
}

function updateTransferControls() {
  const master = fieldInput("transfer_motion/enabled");
  const dependentPaths = [
    "transfer_motion/preparation_ik_attempts",
    "transfer_motion/joint_speed_deg_s",
    "transfer_motion/joint_acc_deg_s2",
    "transfer_motion/blend_radius_mm",
    "transfer_motion/timeout_sec",
    "transfer_motion/max_other_joint_jump_deg",
    "transfer_motion/max_j6_jump_deg",
  ];
  dependentPaths.forEach((path) => {
    const input = fieldInput(path);
    if (input) input.disabled = !!master && !master.checked;
  });
  renderRobotSafety();
  updateExecutionApprovalButton();
}

function manualApprovalConfigured() {
  const transfer = fieldInput("transfer_motion/enabled");
  return executionApprovalRequired(transfer && transfer.checked);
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
    ? "高位转运准备完成；点击后会再次复核机械臂状态"
    : view.label;
}

function updateFormalRunAvailability() {
  const runtimeRunning = !!(
    runApp.runStatus && runApp.runStatus.runtime.running);
  [$('startRequired'), $('startAdvanced')].forEach((button) => {
    button.disabled = runtimeRunning;
    button.title = runtimeRunning ? "已有运行进程" : "";
  });
  const robotReady = !!(
    runApp.status && runApp.status.robot.connection_state === "ready");
  [$('homeRequired'), $('homeAdvanced')].forEach((button) => {
    button.disabled = runtimeRunning || !robotReady;
    button.title = runtimeRunning
      ? "运行流程活动时不能并发回零"
      : robotReady ? "调用机械臂 go_home" : "机械臂尚未就绪";
  });
  const advExport = $("exportLabelmeAdvancedDraft");
  if (advExport) {
    const total = Number($("advancedTotal") && $("advancedTotal").value || 0);
    const orderOk = Array.isArray(runApp.advancedOrder)
      && runApp.advancedOrder.length > 0;
    const invalidTotal = !Number.isInteger(total) || total < 1 || total > 35;
    const shouldDisable = runtimeRunning || !orderOk || invalidTotal;
    advExport.disabled = !!shouldDisable;
    advExport.title = runtimeRunning
      ? "已有运行进程"
      : !orderOk
        ? "请先在进阶运行中填写颜色顺序"
        : invalidTotal
          ? "请先填写 1-35 的进阶目标数量"
          : "";
  }
  updateExecutionApprovalButton();
}

function renderPlacementSource() {
  const manual = $("useManualTrayCorners").checked;
  const visual = $("useVisualTray").checked;
  $("placementSourceState").textContent = manual
    ? "当前：手动四角标定"
    : visual
      ? "当前：视觉识别托盘（自动）"
      : "当前：静态放置标定";
  $("visualTrayWarning").hidden = !visual;
  const locked = !!(
    runApp.runStatus && runApp.runStatus.runtime.running);
  $("useVisualTray").disabled = locked;
  $("useManualTrayCorners").disabled = locked;
}

// 联动：手动四角依赖视觉托盘（use_manual_tray_corners 只在 use_visual_tray
// 为 true 时生效），勾选手动自动勾选视觉；取消视觉自动取消手动。
function syncPlacementSource() {
  const manual = $("useManualTrayCorners");
  const visual = $("useVisualTray");
  if (manual.checked && !visual.checked) {
    visual.checked = true;
  } else if (!visual.checked && manual.checked) {
    manual.checked = false;
  }
  renderPlacementSource();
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
    details.open = ["视觉基础", "高位关节转运",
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
  } else {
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
  updateFormalRunAvailability();
}

async function loadRunConfig() {
  const data = await getJson("/api/run/config");
  runApp.config = data;
  runApp.safetyPolicy = data.safety_policy || runApp.safetyPolicy;
  runApp.advancedColors = data.advanced_colors || [];
  $("useVisualTray").checked = !!(
    data.placement_source && data.placement_source.use_visual_tray);
  $("useManualTrayCorners").checked = !!(
    data.placement_source && data.placement_source.use_manual_tray_corners);
  renderPlacementSource();
  renderParams(data);
  const transfer = fieldInput("transfer_motion/enabled");
  if (transfer) transfer.addEventListener("change", updateTransferControls);
  updateTransferControls();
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
  const topFaceMethod = String(params["vision/top_face_refine/method"] || "hsv").trim();
  if (topFaceMethod !== "hsv" && topFaceMethod !== "yolo") {
    throw new Error("顶面精修方式（vision/top_face_refine/method）必须是 hsv 或 yolo");
  }
  if (topFaceMethod === "yolo") {
    const modelPath = String(params["vision/top_face_refine/yolo/model_path"] || "").trim();
    if (!modelPath) {
      throw new Error("YOLO 模型路径（vision/top_face_refine/yolo/model_path）不能为空");
    }
  }
  const yoloImgSize = integerParam(
    params, "vision/top_face_refine/yolo/imgsz", "YOLO imgsz");
  if (yoloImgSize < 32 || yoloImgSize > 2048) {
    throw new Error("YOLO imgsz（vision/top_face_refine/yolo/imgsz）必须在 32 到 2048 之间");
  }
  const yoloConf = numberParam(
    params, "vision/top_face_refine/yolo/conf", "YOLO conf");
  if (yoloConf <= 0 || yoloConf > 1) {
    throw new Error("YOLO conf（vision/top_face_refine/yolo/conf）必须在 (0,1] 范围内");
  }
  const yoloRoiExpand = integerParam(
    params, "vision/top_face_refine/yolo/roi_expand_px", "YOLO ROI 外扩像素");
  if (yoloRoiExpand < 0 || yoloRoiExpand > maxTopFaceRoiExpandPx) {
    throw new Error(`YOLO ROI 外扩像素（vision/top_face_refine/yolo/roi_expand_px）必须在 0 到 ${maxTopFaceRoiExpandPx} 之间`);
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
  const ikAttempts = integerParam(
    params, "transfer_motion/preparation_ik_attempts", "每步 IK 尝试次数");
  if (ikAttempts < 1 || ikAttempts > 5) {
    throw new Error("每步 IK 尝试次数必须在 1–5 之间");
  }
  [
    ["transfer_motion/joint_speed_deg_s", "关节转运速度"],
    ["transfer_motion/joint_acc_deg_s2", "关节转运加速度"],
    ["transfer_motion/timeout_sec", "关节转运超时"],
    ["transfer_motion/max_other_joint_jump_deg", "J1–J5 最大跳变"],
    ["transfer_motion/max_j6_jump_deg", "J6 最大跳变"],
  ].forEach(([path, label]) => {
    if (numberParam(params, path, label) <= 0) {
      throw new Error(`${label}（${path}）必须大于 0`);
    }
  });
  if (numberParam(params, "transfer_motion/joint_speed_deg_s", "关节转运速度") > 120) {
    throw new Error("关节转运速度不能超过 120°/s");
  }
  const blendRadius = numberParam(
    params, "transfer_motion/blend_radius_mm", "关节—直线融合半径");
  if (blendRadius < 0 || blendRadius > 25) {
    throw new Error("关节—直线融合半径必须在 0–25 mm 之间");
  }
  if (numberParam(params, "transfer_motion/max_j6_jump_deg", "J6 最大跳变") > 180) {
    throw new Error("J6 最大跳变不能超过 180°");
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

function manualDisplayMapping() {
  const image = $("manualImage");
  const canvas = $("manualOverlay");
  const rect = canvas.getBoundingClientRect();
  const imageWidth = image.naturalWidth || 0;
  const imageHeight = image.naturalHeight || 0;
  if (imageWidth <= 0 || imageHeight <= 0 || rect.width <= 0 || rect.height <= 0) {
    return null;
  }
  const scale = Math.min(rect.width / imageWidth, rect.height / imageHeight);
  const drawnWidth = imageWidth * scale;
  const drawnHeight = imageHeight * scale;
  return {
    imageWidth,
    imageHeight,
    scale,
    offsetX: (rect.width - drawnWidth) / 2,
    offsetY: (rect.height - drawnHeight) / 2,
  };
}

function manualImageToCanvas(point, mapping) {
  return {
    x: mapping.offsetX + point.x * mapping.scale,
    y: mapping.offsetY + point.y * mapping.scale,
  };
}

function manualCanvasToImage(event) {
  const canvas = $("manualOverlay");
  const rect = canvas.getBoundingClientRect();
  const mapping = manualDisplayMapping();
  if (!mapping) return null;
  const x = (event.clientX - rect.left - mapping.offsetX) / mapping.scale;
  const y = (event.clientY - rect.top - mapping.offsetY) / mapping.scale;
  if (x < 0 || y < 0 || x > mapping.imageWidth || y > mapping.imageHeight) {
    return null;
  }
  return { x, y };
}

function resizeManualCanvas() {
  const canvas = $("manualOverlay");
  const rect = canvas.getBoundingClientRect();
  const width = Math.max(1, Math.round(rect.width));
  const height = Math.max(1, Math.round(rect.height));
  if (canvas.width !== width || canvas.height !== height) {
    canvas.width = width;
    canvas.height = height;
  }
}

function drawManualPolygon(ctx, points, color, closed) {
  const mapping = manualDisplayMapping();
  if (!mapping || !points.length) return;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = 2;
  ctx.beginPath();
  points.forEach((point, index) => {
    const canvasPoint = manualImageToCanvas(point, mapping);
    if (index === 0) {
      ctx.moveTo(canvasPoint.x, canvasPoint.y);
    } else {
      ctx.lineTo(canvasPoint.x, canvasPoint.y);
    }
  });
  if (closed) ctx.closePath();
  ctx.stroke();
  points.forEach((point) => {
    const canvasPoint = manualImageToCanvas(point, mapping);
    ctx.beginPath();
    ctx.arc(canvasPoint.x, canvasPoint.y, 4, 0, Math.PI * 2);
    ctx.fill();
  });
  if (closed && points.length >= 3) {
    const geometry = manualPolygonGeometry(points);
    const center = manualImageToCanvas(
      { x: geometry.center_x, y: geometry.center_y }, mapping);
    ctx.beginPath();
    ctx.arc(center.x, center.y, 5, 0, Math.PI * 2);
    ctx.fillStyle = "#ffffff";
    ctx.fill();
    ctx.stroke();
  }
  ctx.restore();
}

function renderManualAnnotations() {
  resizeManualCanvas();
  const canvas = $("manualOverlay");
  const ctx = canvas.getContext("2d");
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  runApp.manual.annotations.forEach((annotation) => {
    drawManualPolygon(
      ctx,
      annotation.points,
      manualColorStroke[annotation.color] || "#22c55e",
      true);
  });
  drawManualPolygon(ctx, runApp.manual.activePoints, "#ffffff", false);

  $("manualActiveInfo").textContent =
    `当前 polygon：${runApp.manual.activePoints.length} 点`;
  if (!runApp.manual.annotations.length) {
    $("manualSummary").textContent = "尚无人工标注";
    return;
  }
  $("manualSummary").textContent = runApp.manual.annotations.map((annotation, index) => {
    const g = annotation.geometry;
    return `${index + 1}. ${annotation.color} points=${annotation.points.length} `
      + `center=(${g.center_x.toFixed(1)}, ${g.center_y.toFixed(1)}) `
      + `yaw=${g.yaw_deg.toFixed(1)}° area=${g.area_px.toFixed(0)}px`;
  }).join("\n");
}

function syncManualImageToLatest() {
  const live = $("liveImage");
  const manual = $("manualImage");
  if (!live || !manual) return;
  manual.src = live.src || `/api/image/latest.jpg?t=${Date.now()}`;
}

function finishManualPolygon() {
  const points = runApp.manual.activePoints.slice();
  if (points.length < 3) {
    throw new Error("当前顶面至少需要 3 个点");
  }
  const color = $("manualColor").value;
  runApp.manual.annotations.push({
    color,
    points,
    geometry: manualPolygonGeometry(points),
  });
  runApp.manual.activePoints = [];
  renderManualAnnotations();
}

async function saveManualAnnotations() {
  if (!runApp.manual.annotations.length) {
    throw new Error("没有人工标注可保存");
  }
  const image = $("manualImage");
  const imageWidth = image.naturalWidth;
  const imageHeight = image.naturalHeight;
  if (!imageWidth || !imageHeight) {
    throw new Error("人工标注图像尚未加载");
  }
  const basename = `manual_${Date.now()}`;
  const payload = buildManualLabelmePayload({
    imageWidth,
    imageHeight,
    imagePath: `${basename}.png`,
    annotations: runApp.manual.annotations,
  });
  const data = await post("/api/manual-annotations/save", {
    basename,
    labelme_json: JSON.stringify(payload),
  });
  toast(`人工标注已保存：${data.json_path}`);
}

function bindManualAnnotation() {
  const canvas = $("manualOverlay");
  const image = $("manualImage");
  if (!canvas || !image) return;
  image.onload = renderManualAnnotations;
  canvas.onclick = (event) => {
    const point = manualCanvasToImage(event);
    if (!point) return;
    runApp.manual.activePoints.push(point);
    renderManualAnnotations();
  };
  $("manualUseLatestImage").onclick = () => {
    syncManualImageToLatest();
    toast("人工编辑图已同步到当前实时图");
  };
  $("manualFinishPolygon").onclick = () => safeAction(async () => {
    finishManualPolygon();
    toast("已添加一个人工顶面");
  });
  $("manualUndoPoint").onclick = () => {
    runApp.manual.activePoints.pop();
    renderManualAnnotations();
  };
  $("manualDeleteLast").onclick = () => {
    runApp.manual.annotations.pop();
    renderManualAnnotations();
  };
  $("manualClear").onclick = () => {
    runApp.manual.annotations = [];
    runApp.manual.activePoints = [];
    renderManualAnnotations();
  };
  $("manualSave").onclick = () => safeAction(saveManualAnnotations);
  window.addEventListener("resize", renderManualAnnotations);
}

function renderLabelmeDraft() {
  const status = $("labelmeDraftStatus");
  const command = $("labelmeDraftCommand");
  const open = $("openLabelmeDraft");
  const load = $("loadLabelmeResult");
  const start = $("startManualRequired");
  const resultStatus = $("labelmeResultStatus");
  if (!status || !command || !open) return;
  const draft = runApp.labelmeDraft;
  if (!draft) {
    status.textContent = "尚未导出。点击导出会使用当前实时去畸变图生成草稿。";
    command.textContent = "-";
    open.disabled = true;
    if (load) load.disabled = true;
    if (start) start.disabled = true;
    if (resultStatus) resultStatus.textContent = "尚未读取。请在 LabelMe 中 Ctrl+S 保存后再读取。";
    return;
  }
  const gate = draft.gate_ready
    ? "视觉门通过"
    : `视觉门未通过：${draft.gate_reason || "-"}`;
  status.textContent = `已导出 ${draft.target_count}/${draft.expected_count} 个草稿框；${gate}\nclean: ${draft.image_path}\ndebug: ${draft.debug_path}\njson: ${draft.json_path}`;
  command.textContent = labelmeDraftCommand(draft);
  open.disabled = false;
  if (load) load.disabled = false;
  renderLabelmeResult();
}

function labelmeCountsText(counts) {
  if (!counts) return "-";
  return ["YELLOW", "PURPLE", "GREEN", "BLUE", "ORANGE", "BROWN", "RED"]
    .map((color) => `${color}=${counts[color] || 0}`)
    .join(", ");
}

function renderLabelmeResult() {
  const status = $("labelmeResultStatus");
  const startRequired = $("startManualRequired");
  const startAdvanced = $("startManualAdvanced");
  if (!status || !startRequired) return;
  const result = runApp.labelmeResult;
  if (!result) {
    status.textContent = "尚未读取。请在 LabelMe 中 Ctrl+S 保存后再读取。";
    startRequired.disabled = true;
    if (startAdvanced) startAdvanced.disabled = true;
    return;
  }
  const warnings = result.warnings && result.warnings.length
    ? `\n警告：${result.warnings.join("; ")}`
    : "";
  status.textContent =
    `已读取 ${result.target_count}/${result.expected_count} 个修正框；${labelmeCountsText(result.counts)}\n` +
    `debug: ${result.debug_path}\njson: ${result.json_path}${warnings}`;
  startRequired.disabled = false;
  if (startAdvanced) startAdvanced.disabled = false;
}

async function runExportLabelmeDraft(
  endpoint, buttonId, buttonLabel, statusText, params = {}) {
  const button = $(buttonId);
  const status = $("labelmeDraftStatus");
  const command = $("labelmeDraftCommand");
  const open = $("openLabelmeDraft");
  if (button) {
    button.disabled = true;
    button.textContent = "正在导出…";
  }
  if (status) {
    status.textContent = statusText;
  }
  if (command) command.textContent = "-";
  if (open) open.disabled = true;
  try {
    const draft = await post(endpoint, params);
    runApp.labelmeDraft = draft;
    runApp.labelmeResult = null;
    renderLabelmeDraft();
    refreshImages();
    toast(`LabelMe 草稿已导出：${draft.json_path}`);
  } catch (error) {
    if (status) {
      status.textContent = `导出失败：${error.message || error}`;
    }
    throw error;
  } finally {
    if (button) {
      button.disabled = false;
      button.textContent = buttonLabel;
    }
  }
}

async function exportLabelmeDraft() {
  await runExportLabelmeDraft(
    "/api/manual-annotations/export-labelme-draft",
    "exportLabelmeDraft",
    "导出必选任务草稿",
    "正在导出必选任务 LabelMe 草稿：正在读取当前去畸变图并运行正式视觉管线…");
}

async function exportLabelmeAdvancedDraft() {
  validateAdvanced();
  const total = $("advancedTotal").value;
  const order = advancedCsv();
  await runExportLabelmeDraft(
    "/api/manual-annotations/export-labelme-draft-advanced",
    "exportLabelmeAdvancedDraft",
    "导出进阶任务草稿",
    `正在导出进阶任务 LabelMe 草稿：将按目标数量 ${total} 判断视觉门…`,
    { advanced_expected_total: total, advanced_color_order: order });
}

async function loadLabelmeResult() {
  if (!runApp.labelmeDraft || !runApp.labelmeDraft.json_path) {
    throw new Error("请先导出 LabelMe 草稿");
  }
  const button = $("loadLabelmeResult");
  const status = $("labelmeResultStatus");
  if (button) {
    button.disabled = true;
    button.textContent = "正在读取…";
  }
  if (status) {
    status.textContent = "正在读取 LabelMe 保存后的 JSON 并生成修正版预览图…";
  }
  try {
    const result = await post("/api/manual-annotations/load-labelme-result", {
      json_path: runApp.labelmeDraft.json_path,
    });
    runApp.labelmeResult = result;
    renderLabelmeResult();
    refreshImages();
    toast(`LabelMe 修改结果已读取：${result.target_count}/${result.expected_count}`);
  } finally {
    if (button) {
      button.disabled = false;
      button.textContent = "读取修改结果";
    }
  }
}

async function openLabelmeDraft() {
  if (!runApp.labelmeDraft || !runApp.labelmeDraft.json_path) {
    throw new Error("请先导出 LabelMe 草稿");
  }
  await post("/api/manual-annotations/open-labelme", {
    json_path: runApp.labelmeDraft.json_path,
  });
  toast("已请求打开 LabelMe；如果没有弹出窗口，请在终端执行页面显示的 labelme 命令");
}

async function exportTrayCorners() {
  const button = $("exportTrayCorners");
  const status = $("trayCornersStatus");
  if (button) {
    button.disabled = true;
    button.textContent = "正在导出…";
  }
  if (status) status.textContent = "正在导出托盘角点草稿…";
  try {
    const data = await post("/api/manual-annotations/export-tray-corners");
    runApp.trayCornersDraft = data;
    toast(`托盘角点草稿已导出：${data.json_path}`);
    updateTrayCornersButtons();
    if (status) status.textContent = `已导出：${data.json_path}`;
  } catch (error) {
    if (status) status.textContent = `导出失败：${error.message || error}`;
    throw error;
  } finally {
    if (button) {
      button.disabled = false;
      button.textContent = "导出托盘角点草稿";
    }
  }
}

async function openTrayCornersLabelme() {
  if (!runApp.trayCornersDraft || !runApp.trayCornersDraft.json_path) {
    throw new Error("请先导出托盘角点草稿");
  }
  await post("/api/manual-annotations/open-labelme", {
    json_path: runApp.trayCornersDraft.json_path,
  });
  toast("已请求打开 LabelMe；请用 Point 工具标注 TL/TR/BL/BR 四个角孔");
}

async function loadTrayCorners() {
  if (!runApp.trayCornersDraft || !runApp.trayCornersDraft.json_path) {
    throw new Error("请先导出托盘角点草稿");
  }
  const button = $("loadTrayCorners");
  const status = $("trayCornersStatus");
  if (button) {
    button.disabled = true;
    button.textContent = "正在读取…";
  }
  try {
    const data = await post("/api/manual-annotations/load-tray-corners", {
      json_path: runApp.trayCornersDraft.json_path,
    });
    toast(`手动托盘四角已保存：TL[${data.tl}] TR[${data.tr}] BL[${data.bl}] BR[${data.br}]；已启用手动托盘标定`);
    if (status) {
      status.textContent = `已标定：TL[${data.tl}] TR[${data.tr}] BL[${data.bl}] BR[${data.br}]`;
    }
  } finally {
    if (button) {
      button.disabled = false;
      button.textContent = "读取四角标定";
    }
  }
}

function updateTrayCornersButtons() {
  const hasDraft = !!(runApp.trayCornersDraft && runApp.trayCornersDraft.json_path);
  const open = $("openTrayCornersLabelme");
  const load = $("loadTrayCorners");
  if (open) open.disabled = !hasDraft;
  if (load) load.disabled = !hasDraft;
}

function bind() {
  bindManualAnnotation();
  renderLabelmeDraft();
  $("useVisualTray").addEventListener("change", syncPlacementSource);
  $("useManualTrayCorners").addEventListener("change", syncPlacementSource);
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
  $("exportLabelmeDraft").onclick = () => safeAction(exportLabelmeDraft);
  $("exportLabelmeAdvancedDraft").onclick =
    () => safeAction(exportLabelmeAdvancedDraft);
  $("openLabelmeDraft").onclick = () => safeAction(openLabelmeDraft);
  $("loadLabelmeResult").onclick = () => safeAction(loadLabelmeResult);
  $("exportTrayCorners").onclick = () => safeAction(exportTrayCorners);
  $("openTrayCornersLabelme").onclick = () => safeAction(openTrayCornersLabelme);
  $("loadTrayCorners").onclick = () => safeAction(loadTrayCorners);
  updateTrayCornersButtons();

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

  $("startManualRequired").onclick = () => safeAction(async () => {
    if (!runApp.labelmeResult || !runApp.labelmeResult.json_path) {
      throw new Error("请先读取 LabelMe 修改结果");
    }
    const params = collectParams();
    validateRunParams(params, { formalRun: true });
    params.manual_labelme_path = runApp.labelmeResult.json_path;
    const data = await post("/api/run/manual-required/start", params);
    syncCameraInputs({
      color_exposure: params["camera/color_exposure"],
      color_gain: params["camera/color_gain"],
    }, true);
    toast(`人工修正必选任务已启动，备份: ${data.backup_path}`);
  });

  $("startManualAdvanced").onclick = () => safeAction(async () => {
    if (!runApp.labelmeResult || !runApp.labelmeResult.json_path) {
      throw new Error("请先读取 LabelMe 修改结果");
    }
    validateAdvanced();
    const params = collectParams();
    validateRunParams(params, { formalRun: true });
    params.manual_labelme_path = runApp.labelmeResult.json_path;
    params["execution/advanced_expected_total"] = $("advancedTotal").value;
    params["execution/advanced_color_order"] = advancedCsv();
    const data = await post("/api/run/manual-advanced/start", params);
    syncCameraInputs({
      color_exposure: params["camera/color_exposure"],
      color_gain: params["camera/color_gain"],
    }, true);
    toast(`人工修正进阶任务已启动，备份: ${data.backup_path}`);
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
  $("advancedTotal").addEventListener("input", updateFormalRunAvailability);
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
  syncManualImageToLatest();
  setInterval(poll, 1000);
  setInterval(refreshImages, 1200);
});

if (typeof module !== "undefined" && module.exports) {
  module.exports = {
    executionApprovalRequired,
    effectiveExecutionApprovalRequired,
    executionApprovalView,
    manualPolygonGeometry,
    buildManualLabelmePayload,
    labelmeDraftCommand,
  };
}
