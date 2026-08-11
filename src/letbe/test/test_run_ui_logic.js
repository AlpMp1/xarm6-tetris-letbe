"use strict";

const assert = require("node:assert/strict");
global.window = { addEventListener() {} };
const {
  executionApprovalRequired,
  effectiveExecutionApprovalRequired,
  executionApprovalView,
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

console.log("run UI logic tests passed");
