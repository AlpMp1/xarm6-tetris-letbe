const $ = (id) => document.getElementById(id);
const ROBOT_IP_KEY = "letbe.robot_ip";

const app = {
  status: null,
  pickRows: [],
  placeRows: [],
  selected: { area: "", session_id: "", label: "" },
  lastPickFit: null,
  lastPlaceFit: null,
  pickLabelmeDraft: null,
  trayCornersDraft: null,
  trayVerify: {
    generation: 0,
    valid: false,
    safeMoved: false,
    busy: false,
  },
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

function shortSession(session) {
  if (!session) return "-";
  return session.id.replace("_session_", ":");
}

function renderStatus() {
  const s = app.status;
  if (!s) return;
  setPill($("cameraStatus"), "camera", s.processes.camera.running);
  setPill($("rectifiedStatus"), "rectified", s.processes.rectified.running);
  const connectionState = s.robot.connection_state || "stopped";
  setPill($("xarmStatus"), `xArm ${connectionState}`,
          connectionState === "ready");
  $("sessionStatus").textContent =
    `pick: ${shortSession(s.sessions.pick)} / place: ${shortSession(s.sessions.place)}`;
  const sel = s.selection && s.selection.label
    ? `${s.selection.area} ${s.selection.label}`
    : "-";
  $("selectedStatus").textContent = `selected: ${sel}`;
  $("poseText").textContent = s.robot.has_pose
    ? `pose: ${s.robot.pose.map((v) => Number(v).toFixed(2)).join(", ")} age=${Number(s.robot.pose_age_sec).toFixed(2)}s`
    : "pose: -";
  const robotIp = $("robotIp");
  if (!robotIp.dataset.userEdited && !robotIp.value && s.defaults.robot_ip) {
    robotIp.value = s.defaults.robot_ip;
  }
  syncTrayVerificationFromStatus();
}

function renderTrayVerifyControls() {
  const state = app.trayVerify;
  $("captureTrayVerify").disabled = state.busy;
  $("trayGridX").disabled = state.busy;
  $("trayGridY").disabled = state.busy;
  $("trayClearance").disabled = state.busy;
  $("moveTraySafe").disabled = !state.valid || state.busy;
  $("descendTrayVerify").disabled =
    !state.valid || !state.safeMoved || state.busy;
}

function syncTrayVerificationFromStatus() {
  const backend = app.status && app.status.tray_verification;
  if (!backend) return;
  const changed = app.trayVerify.generation !== Number(backend.generation)
    || app.trayVerify.valid !== !!backend.valid
    || app.trayVerify.safeMoved !== !!backend.safe_move_completed;
  app.trayVerify.generation = Number(backend.generation) || 0;
  app.trayVerify.valid = !!backend.valid;
  app.trayVerify.safeMoved = !!backend.safe_move_completed;
  if (changed) {
    if (backend.valid) {
      $("trayVerifyStatus").textContent =
        `已识别 ${backend.points}/140；选中 (${backend.selected[0]}, ${backend.selected[1]})`;
    } else {
      $("trayVerifyStatus").textContent =
        backend.status && backend.status !== "NO_GRID"
          ? `未就绪：${backend.status}`
          : "尚未识别";
    }
  }
  renderTrayVerifyControls();
}

function fmt(v) {
  if (v === null || v === undefined) return "";
  return Number(v).toFixed(3);
}

function renderRows(area, rows) {
  const table = area === "pick" ? $("pickTable") : $("placeTable");
  const selected = app.status ? app.status.selection : {};
  table.innerHTML = `
    <thead>
      <tr>
        <th>编号</th><th>${area === "pick" ? "u" : "board x"}</th><th>${area === "pick" ? "v" : "board y"}</th>
        <th>robot x</th><th>robot y</th><th>robot z</th><th>roll</th><th>pitch</th><th>yaw</th><th>状态</th>
      </tr>
    </thead>
    <tbody></tbody>`;
  const tbody = table.querySelector("tbody");
  rows.forEach((row) => {
    const tr = document.createElement("tr");
    if (selected && selected.area === area && selected.label === row.label) {
      tr.classList.add("selected");
    }
    if (row.pose_needs_review) tr.classList.add("needs-review");
    tr.innerHTML = `
      <td>${row.label}</td>
      <td>${fmt(row.source_x)}</td>
      <td>${fmt(row.source_y)}</td>
      <td>${fmt(row.robot_x)}</td>
      <td>${fmt(row.robot_y)}</td>
      <td>${fmt(row.robot_z)}</td>
      <td>${fmt(row.robot_roll)}</td>
      <td>${fmt(row.robot_pitch)}</td>
      <td>${fmt(row.robot_yaw)}</td>
      <td>${row.pose_needs_review ? "复核" : ""}</td>`;
    tr.addEventListener("click", () => selectRow(area, row));
    tbody.appendChild(tr);
  });
}

async function selectRow(area, row) {
  const session = area === "pick" ? app.status.sessions.pick : app.status.sessions.place;
  if (!session) return;
  await post("/api/selection/set", { area, session_id: session.id, label: row.label });
  app.selected = { area, session_id: session.id, label: row.label };
  if (area === "place") {
    $("placeLabel").value = row.label;
    $("placeX").value = row.source_x ?? "";
    $("placeY").value = row.source_y ?? "";
  }
  await poll();
}

async function loadRows() {
  if (app.status && app.status.sessions.pick) {
    try {
      const data = await getJson("/api/pairs/pick");
      app.pickRows = data.rows || [];
      renderRows("pick", app.pickRows);
    } catch (e) {
      app.pickRows = [];
      renderRows("pick", app.pickRows);
    }
  }
  if (app.status && app.status.sessions.place) {
    try {
      const data = await getJson("/api/pairs/place");
      app.placeRows = data.rows || [];
      renderRows("place", app.placeRows);
    } catch (e) {
      app.placeRows = [];
      renderRows("place", app.placeRows);
    }
  }
}

async function loadLogs() {
  try {
    const data = await getJson("/api/logs");
    $("logs").innerHTML = "";
    (data.logs || []).slice(-80).reverse().forEach((entry) => {
      const line = document.createElement("div");
      line.className = `log-line ${entry.level}`;
      line.textContent = `${entry.time} ${entry.source} ${entry.level} ${entry.message}`;
      $("logs").appendChild(line);
    });
  } catch (e) {
    toast(e.message, "error");
  }
}

function refreshImages() {
  const t = Date.now();
  $("liveImage").src = `/api/image/latest.jpg?t=${t}`;
  $("debugImage").src = `/api/image/debug.jpg?t=${t}`;
}

async function poll() {
  try {
    app.status = await getJson("/api/status");
    renderStatus();
    await loadRows();
    await loadLogs();
  } catch (e) {
    toast(e.message, "error");
  }
}

function selectedPayload() {
  const sel = app.status ? app.status.selection : app.selected;
  return {
    area: sel.area,
    session_id: sel.session_id,
    label: sel.label,
  };
}

function hsvPayload() {
  return {
    top_face_refine_enabled: $("topFaceEnabled").checked ? 1 : 0,
    top_face_backend: $("topFaceBackend").value,
    fallback_to_rect: $("fallbackRect").checked ? 1 : 0,
    roi_expand: $("roiExpand").value,
    yolo_model_path: $("pickYoloModelPath").value.trim(),
    yolo_service_name: $("pickYoloServiceName").value.trim(),
    yolo_imgsz: $("pickYoloImgSize").value,
    yolo_conf: $("pickYoloConf").value,
    yolo_roi_expand_px: $("pickYoloRoiExpand").value,
    yolo_fallback_to_hsv: $("pickYoloFallbackHsv").checked ? 1 : 0,
    top_v_percentile: $("topVPercentile").value,
    top_v_offset: $("topVOffset").value,
    top_s_min: $("topSMin").value,
    top_s_max: $("topSMax").value,
    top_h_min: $("topHMin").value,
    top_h_max: $("topHMax").value,
    top_open_size: $("topOpen").value,
    top_close_size: $("topClose").value,
    top_area_ratio_min: $("topAreaMin").value,
    top_area_ratio_max: $("topAreaMax").value,
    top_ratio_min: $("topRatioMin").value,
    top_ratio_max: $("topRatioMax").value,
  };
}

function syncPickPixelMethod() {
  const circle = $("pickPixelMethod").value === "circle_middle";
  $("pickCount").disabled = circle;
  if (circle) $("pickCount").value = "1";
  $("squareHsvPanel").hidden = circle;
}

async function safeAction(fn) {
  try {
    await fn();
    await poll();
  } catch (e) {
    toast(e.message, "error");
  }
}

async function trayBusyAction(fn) {
  if (app.trayVerify.busy) return;
  app.trayVerify.busy = true;
  renderTrayVerifyControls();
  try {
    await safeAction(fn);
  } finally {
    app.trayVerify.busy = false;
    renderTrayVerifyControls();
  }
}

function traySelection() {
  const gridX = Number($("trayGridX").value);
  const gridY = Number($("trayGridY").value);
  if (!Number.isInteger(gridX) || gridX < 0 || gridX > 9 ||
      !Number.isInteger(gridY) || gridY < 0 || gridY > 13) {
    throw new Error("托盘 X 必须是 0-9、Y 必须是 0-13 的整数");
  }
  return { gridX, gridY };
}

function trayClearance() {
  const value = Number($("trayClearance").value);
  if (!Number.isFinite(value) || value <= 0) {
    throw new Error("下降间隙必须是大于 0 的有限数字");
  }
  return value;
}

function isEditingText() {
  const active = document.activeElement;
  if (!active) return false;
  return ["INPUT", "TEXTAREA", "SELECT", "BUTTON"].includes(active.tagName);
}

function bind() {
  $("pickPixelMethod").addEventListener("change", syncPickPixelMethod);
  syncPickPixelMethod();

  $("robotIp").addEventListener("input", () => {
    $("robotIp").dataset.userEdited = "1";
  });
  $("robotIp").addEventListener("change", () => {
    localStorage.setItem(ROBOT_IP_KEY, $("robotIp").value.trim());
  });
  $("startCamera").onclick = () => safeAction(async () => {
    await post("/api/process/camera/start", {
      color_exposure: $("colorExposure").value,
      color_gain: $("colorGain").value,
    });
    toast(`相机已启动 exposure=${$("colorExposure").value} gain=${$("colorGain").value}`);
  });
  $("stopCamera").onclick = () => safeAction(async () => {
    await post("/api/process/camera/stop");
    toast("相机已停止");
  });
  $("startRectified").onclick = () => safeAction(async () => {
    await post("/api/process/rectified/start");
    toast("rectified 已启动");
  });
  $("stopRectified").onclick = () => safeAction(async () => {
    await post("/api/process/rectified/stop");
    toast("rectified 已停止");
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

  $("previewPickSquares").onclick = () => previewPickSquares();
  $("exportPickSquareDraft").onclick = () => exportPickSquareDraft();
  $("openPickLabelme").onclick = () => openPickSquareLabelme();
  $("reviewPickSquareResult").onclick = () => reviewPickSquareResult();
  $("writePickSquareResult").onclick = () => writePickSquareResult();
  updatePickSquareDraftButtons();
  $("exportTrayCorners").onclick = () => exportTrayCorners();
  $("openTrayCornersLabelme").onclick = () => openTrayCornersLabelme();
  $("loadTrayCorners").onclick = () => loadTrayCorners();
  updateTrayCornersButtons();
  $("createPick").onclick = () => safeAction(async () => {
    const data = await post("/api/session/pick/create");
    toast(`取料目录已创建: ${data.session.id}`);
  });
  $("createPlace").onclick = () => safeAction(async () => {
    const data = await post("/api/session/place/create");
    toast(`放置目录已创建: ${data.session.id}`);
  });
  $("initPlace").onclick = () => safeAction(async () => {
    const data = await post("/api/place/init-template", {
      session_id: app.status.sessions.place && app.status.sessions.place.id,
    });
    toast(`默认 9 点已生成: ${data.count} 点`);
  });

  $("saveCapture").onclick = () => capturePick();

  $("savePlaceCoord").onclick = () => safeAction(async () => {
    await post("/api/pairs/place/upsert-source", {
      session_id: app.status.sessions.place && app.status.sessions.place.id,
      label: $("placeLabel").value,
      source_x: $("placeX").value,
      source_y: $("placeY").value,
    });
    toast(`放置坐标已保存: ${$("placeLabel").value}`);
  });

  $("moveStandby").onclick = () => safeAction(async () => {
    const data = await post("/api/robot/move-standby");
    toast(`已回到拍照姿态: ${data.target.map((v) => Number(v).toFixed(2)).join(", ")}`);
  });
  $("moveSelected").onclick = () => safeAction(() => post("/api/robot/move-selected", {
    ...selectedPayload(),
    safe_z: $("safeZ").value,
  }));
  $("writePose").onclick = () => safeAction(async () => {
    await post("/api/robot/write-current-pose", {
      ...selectedPayload(),
    });
    const sel = selectedPayload();
    toast(`当前位姿已写入: ${sel.area} ${sel.label}`);
  });

  $("fitPick").onclick = () => safeAction(async () => {
    app.lastPickFit = await post("/api/fit/pick", {
      session_id: app.status.sessions.pick && app.status.sessions.pick.id,
      model: "auto",
    });
    $("pickFit").textContent = JSON.stringify(app.lastPickFit, null, 2);
    toast(`取料拟合完成: ${app.lastPickFit.model}`);
  });
  $("fitPlace").onclick = () => safeAction(async () => {
    app.lastPlaceFit = await post("/api/fit/place", {
      session_id: app.status.sessions.place && app.status.sessions.place.id,
      model: "auto",
    });
    $("placeFit").textContent = JSON.stringify(app.lastPlaceFit, null, 2);
    toast(`放置拟合完成: ${app.lastPlaceFit.model}`);
  });
  $("writePickConfig").onclick = () => safeAction(async () => {
    const data = await post("/api/config/write-transform", { area: "pick" });
    toast(`取料矩阵已写入，备份: ${data.backup_path}`);
  });
  $("writePlaceConfig").onclick = () => safeAction(async () => {
    const data = await post("/api/config/write-transform", { area: "place" });
    toast(`放置矩阵已写入，备份: ${data.backup_path}`);
  });

  $("captureTrayVerify").onclick = () => trayBusyAction(async () => {
    app.trayVerify.valid = false;
    app.trayVerify.safeMoved = false;
    $("trayVerifyStatus").textContent = "正在回拍照位并等待新帧…";
    renderTrayVerifyControls();
    const data = await post("/api/tray-verify/capture");
    app.trayVerify.generation = Number(data.generation);
    app.trayVerify.valid = true;
    app.trayVerify.safeMoved = false;
    $("trayGridX").value = String(data.selected[0]);
    $("trayGridY").value = String(data.selected[1]);
    $("trayVerifyStatus").textContent =
      `已识别 ${data.points}/140；最大残差 ${Number(data.max_residual_px).toFixed(3)} px`;
    refreshImages();
  });

  const selectTrayPoint = () => {
    app.trayVerify.safeMoved = false;
    renderTrayVerifyControls();
    if (!app.trayVerify.valid) return;
    trayBusyAction(async () => {
      const { gridX, gridY } = traySelection();
      const data = await post("/api/tray-verify/select", {
        generation: app.trayVerify.generation,
        grid_x: gridX,
        grid_y: gridY,
      });
      $("trayVerifyStatus").textContent =
        `选中 (${gridX}, ${gridY})；像素 (${Number(data.pixel[0]).toFixed(2)}, ${Number(data.pixel[1]).toFixed(2)})`;
      refreshImages();
    });
  };
  $("trayGridX").addEventListener("change", selectTrayPoint);
  $("trayGridY").addEventListener("change", selectTrayPoint);

  $("moveTraySafe").onclick = () => trayBusyAction(async () => {
    const { gridX, gridY } = traySelection();
    const safeZ = Number($("safeZ").value);
    if (!Number.isFinite(safeZ)) {
      throw new Error("安全高度 Z 必须是有限数字");
    }
    const clearance = trayClearance();
    const data = await post("/api/tray-verify/move-safe", {
      generation: app.trayVerify.generation,
      grid_x: gridX,
      grid_y: gridY,
      safe_z: safeZ,
      clearance_mm: clearance,
    });
    app.trayVerify.safeMoved = true;
    $("trayVerifyStatus").textContent =
      `已到 (${gridX}, ${gridY}) 上方，安全 Z=${Number(data.target[2]).toFixed(2)} mm`;
    toast("已到选中托盘点上方；确认位置后再点击下降验证");
  });

  $("descendTrayVerify").onclick = () => trayBusyAction(async () => {
    const { gridX, gridY } = traySelection();
    const clearance = trayClearance();
    const data = await post("/api/tray-verify/descend", {
      generation: app.trayVerify.generation,
      grid_x: gridX,
      grid_y: gridY,
      clearance_mm: clearance,
    });
    app.trayVerify.safeMoved = false;
    $("trayVerifyStatus").textContent =
      `已下降到验证 Z=${Number(data.target[2]).toFixed(2)} mm；吸盘未开启`;
    toast("托盘点下降验证完成，吸盘未开启");
  });

  document.querySelectorAll(".tabs button").forEach((button) => {
    button.onclick = () => {
      document.querySelectorAll(".tabs button").forEach((b) => b.classList.remove("active"));
      document.querySelectorAll(".tab").forEach((tab) => tab.classList.remove("active"));
      button.classList.add("active");
      $(button.dataset.tab).classList.add("active");
    };
  });

  document.addEventListener("keydown", (event) => {
    if (event.key === "Enter" && $("pickTab").classList.contains("active") &&
        !isEditingText()) {
      event.preventDefault();
      capturePick();
    }
  });
}

function pickSquareParams() {
  return {
    pixel_method: "square",
    ...hsvPayload(),
  };
}

function pickPickSessionId() {
  if (!app.status || !app.status.sessions || !app.status.sessions.pick) {
    throw new Error("请先创建取料目录");
  }
  return app.status.sessions.pick.id;
}

async function previewPickSquares() {
  await safeAction(async () => {
    const data = await post("/api/pick/preview", pickSquareParams());
    toast(`识别到 ${data.count} 个正方形（只显示框 + 中心点）`);
    // Open a dedicated large recognition window so the operator can zoom in on
    // the small frames; the page itself only refreshes the small debug thumb.
    if (!window.pickPreviewWin || window.pickPreviewWin.closed) {
      window.pickPreviewWin = window.open("/pick_preview.html", "pickPreview");
    }
    if (window.pickPreviewWin) {
      window.pickPreviewWin.focus();
    }
    refreshImages();
  });
}

async function exportPickSquareDraft() {
  await safeAction(async () => {
    pickPickSessionId();
    const data = await post(
      "/api/manual-annotations/export-labelme-draft-pick-square",
      pickSquareParams());
    app.pickLabelmeDraft = data;
    toast(`square 草稿已导出：${data.json_path}`);
    refreshImages();
    updatePickSquareDraftButtons();
  });
}

async function openPickSquareLabelme() {
  await safeAction(async () => {
    if (!app.pickLabelmeDraft || !app.pickLabelmeDraft.json_path) {
      throw new Error("请先导出 square 草稿");
    }
    await post("/api/manual-annotations/open-labelme", {
      json_path: app.pickLabelmeDraft.json_path,
    });
    toast("已请求打开 LabelMe；如未弹出请在终端执行显示的命令");
  });
}

async function reviewPickSquareResult() {
  await safeAction(async () => {
    if (!app.pickLabelmeDraft || !app.pickLabelmeDraft.json_path) {
      throw new Error("请先导出 square 草稿");
    }
    const data = await post(
      "/api/manual-annotations/review-labelme-result-pick-square", {
        json_path: app.pickLabelmeDraft.json_path,
      });
    const warnings = data.warnings && data.warnings.length
      ? ` 警告：${data.warnings.join("; ")}`
      : "";
    toast(`已读取修正 ${data.target_count}/${data.expected_count} 个中心点（未写回），看识别图确认${warnings}`);
    refreshImages();
    if (window.pickPreviewWin && !window.pickPreviewWin.closed) {
      window.pickPreviewWin.focus();
    }
  });
}

async function writePickSquareResult() {
  await safeAction(async () => {
    if (!app.pickLabelmeDraft || !app.pickLabelmeDraft.json_path) {
      throw new Error("请先导出 square 草稿");
    }
    const sessionId = pickPickSessionId();
    const data = await post(
      "/api/manual-annotations/load-labelme-result-pick-square", {
        session_id: sessionId,
        json_path: app.pickLabelmeDraft.json_path,
      });
    const warnings = data.warnings && data.warnings.length
      ? ` 警告：${data.warnings.join("; ")}`
      : "";
    toast(`已写回 ${data.target_count}/${data.expected_count} 个点；请重新拟合取料${warnings}`);
    refreshImages();
  });
}

function updatePickSquareDraftButtons() {
  const hasDraft = !!(app.pickLabelmeDraft && app.pickLabelmeDraft.json_path);
  $("openPickLabelme").disabled = !hasDraft;
  $("reviewPickSquareResult").disabled = !hasDraft;
  $("writePickSquareResult").disabled = !hasDraft;
}

async function exportTrayCorners() {
  await safeAction(async () => {
    const data = await post(
      "/api/manual-annotations/export-tray-corners");
    app.trayCornersDraft = data;
    toast(`托盘角点草稿已导出：${data.json_path}`);
    updateTrayCornersButtons();
  });
}

async function openTrayCornersLabelme() {
  await safeAction(async () => {
    if (!app.trayCornersDraft || !app.trayCornersDraft.json_path) {
      throw new Error("请先导出托盘角点草稿");
    }
    await post("/api/manual-annotations/open-labelme", {
      json_path: app.trayCornersDraft.json_path,
    });
    toast("已请求打开 LabelMe；请用 Point 工具标注 TL/TR/BL/BR 四个角孔");
  });
}

async function loadTrayCorners() {
  await safeAction(async () => {
    if (!app.trayCornersDraft || !app.trayCornersDraft.json_path) {
      throw new Error("请先导出托盘角点草稿");
    }
    const data = await post(
      "/api/manual-annotations/load-tray-corners", {
        json_path: app.trayCornersDraft.json_path,
      });
    toast(`手动托盘四角已保存：TL[${data.tl}] TR[${data.tr}] BL[${data.bl}] BR[${data.br}]；已启用手动托盘标定`);
  });
}

function updateTrayCornersButtons() {
  const hasDraft = !!(app.trayCornersDraft && app.trayCornersDraft.json_path);
  $("openTrayCornersLabelme").disabled = !hasDraft;
  $("loadTrayCorners").disabled = !hasDraft;
}

async function capturePick() {
  await safeAction(async () => {
    if (!app.status.sessions.pick) throw new Error("no pick session");
    const pixelMethod = $("pickPixelMethod").value;
    const data = await post("/api/pick/capture", {
      session_id: app.status.sessions.pick.id,
      pixel_method: pixelMethod,
      round: $("pickRound").value,
      start_label: $("pickStartLabel").value,
      point_count: $("pickCount").value,
      ...hsvPayload(),
    });
    if (pixelMethod === "circle_middle" && data.count === 1) {
      const round = Number.parseInt($("pickRound").value, 10);
      $("pickRound").value = String((Number.isFinite(round) ? round : 1) + 1);
      $("pickStartLabel").value = data.next_label;
    }
    toast(`保存 ${data.count} 个点，需复核 ${data.review_count} 个`);
    refreshImages();
  });
}

window.addEventListener("DOMContentLoaded", () => {
  $("robotIp").value = localStorage.getItem(ROBOT_IP_KEY) || "";
  bind();
  renderTrayVerifyControls();
  poll();
  refreshImages();
  setInterval(poll, 1000);
  setInterval(refreshImages, 1200);
});
