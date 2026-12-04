"use strict";

const assert = require("node:assert/strict");
global.window = { addEventListener() {} };
const {
  executionApprovalRequired,
  effectiveExecutionApprovalRequired,
  executionApprovalView,
  manualPolygonGeometry,
  buildManualLabelmePayload,
  labelmeDraftCommand,
} = require("../web/calibration_ui/run.js");

assert.equal(executionApprovalRequired(true), true);
assert.equal(executionApprovalRequired(false), false);
assert.equal(effectiveExecutionApprovalRequired(true, true, false), true);
assert.equal(effectiveExecutionApprovalRequired(true, false, true), false);
assert.equal(effectiveExecutionApprovalRequired(false, false, true), true);

assert.deepEqual(
  executionApprovalView(false, false, ""),
  { enabled: false, label: "Enter 后直接执行" });
assert.deepEqual(
  executionApprovalView(true, true, "awaiting_execution"),
  { enabled: true, label: "开始执行" });
assert.deepEqual(
  executionApprovalView(true, true, "execution_state_failed"),
  { enabled: false, label: "状态复核失败" });
assert.deepEqual(
  executionApprovalView(true, true, "preparing_transfer"),
  { enabled: false, label: "等待高位转运准备" });

const rectangle = [
  { x: 10, y: 20 },
  { x: 50, y: 20 },
  { x: 50, y: 40 },
  { x: 10, y: 40 },
];
const geometry = manualPolygonGeometry(rectangle);
assert.equal(Number(geometry.center_x.toFixed(3)), 30);
assert.equal(Number(geometry.center_y.toFixed(3)), 30);
assert.equal(Number(geometry.area_px.toFixed(3)), 800);
assert.ok(Math.abs(geometry.yaw_deg) < 1e-6);

const labelme = buildManualLabelmePayload({
  imageWidth: 1280,
  imageHeight: 720,
  imagePath: "manual_001.png",
  annotations: [{ color: "RED", points: rectangle }],
});
assert.equal(labelme.imagePath, "manual_001.png");
assert.equal(labelme.imageWidth, 1280);
assert.equal(labelme.imageHeight, 720);
assert.equal(labelme.shapes.length, 1);
assert.equal(labelme.shapes[0].label, "RED");
assert.deepEqual(labelme.shapes[0].points[0], [10, 20]);

assert.equal(
  labelmeDraftCommand({ json_path: "/tmp/letbe_labelme_drafts/draft.json" }),
  "labelme /tmp/letbe_labelme_drafts/draft.json");
assert.equal(labelmeDraftCommand({}), "");

console.log("run UI logic tests passed");
