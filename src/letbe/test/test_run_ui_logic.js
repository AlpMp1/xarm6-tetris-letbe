"use strict";

const assert = require("node:assert/strict");
global.window = { addEventListener() {} };
const {
  executionApprovalRequired,
  effectiveExecutionApprovalRequired,
  executionApprovalView,
} = require("../web/calibration_ui/run.js");

assert.equal(executionApprovalRequired(true, false, "cartesian"), true);
assert.equal(executionApprovalRequired(false, true, "joint_ik"), true);
assert.equal(executionApprovalRequired(false, true, "cartesian"), false);
assert.equal(executionApprovalRequired(false, false, "joint_ik"), false);
assert.equal(effectiveExecutionApprovalRequired(true, true, false), true);
assert.equal(effectiveExecutionApprovalRequired(true, false, true), false);
assert.equal(effectiveExecutionApprovalRequired(false, false, true), true);

assert.deepEqual(
  executionApprovalView(false, false, ""),
  { enabled: false, label: "当前模式预检后自动执行" });
assert.deepEqual(
  executionApprovalView(true, true, "awaiting_execution"),
  { enabled: true, label: "开始执行" });
assert.deepEqual(
  executionApprovalView(true, true, "preflight_failed"),
  { enabled: false, label: "预检失败，不能执行" });
assert.deepEqual(
  executionApprovalView(true, true, "preflight"),
  { enabled: false, label: "等待整轮预检" });

console.log("run UI logic tests passed");
