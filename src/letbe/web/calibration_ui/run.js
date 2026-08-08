const $ = (id) => document.getElementById(id);
const maxTopFaceRoiExpandPx = 4096;
const ROBOT_IP_KEY = "letbe.robot_ip";

const runApp = {
  status: null,
  runStatus: null,
  config: null,
  advancedOrder: [],
  advancedColors: [],
};

const numericFieldBounds = Object.freeze({
  "vision/top_face_refine/roi_expand_px": [0, maxTopFaceRoiExpandPx],
  "vision/top_face_refine/hist_h_bins": [1, 180],
  "vision/top_face_refine/hist_s_bins": [1, 256],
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
    details.open = ["视觉基础", "运动执行", "Z 模型偏移"].includes(group.title)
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
  runApp.advancedColors = data.advanced_colors || [];
  $("useVisualTray").checked = !!(
    data.placement_source && data.placement_source.use_visual_tray);
  renderPlacementSource();
  renderParams(data);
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
  toast(`参数已保存，备份: ${data.backup_path}`);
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
