# Safe Motion Pipeline Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在不放松接触点、反馈、控制器错误和末步完成检查的前提下，恢复安全高位轨迹的连续排队执行。

**Architecture:** `motion_sequence` 根据显式策略决定抓取抬升和放置抬升是否等待；`pipeline_start_gate` 管理仅由本节点生成、一次性消费的安全尾段授权；planner 显式标记末步。配置和前端只暴露一个流水总开关，关节转运的实时路径检查保持原样。

**Tech Stack:** ROS1、C++17、xArm ROS service、GoogleTest、YAML、原生 JavaScript。

## Global Constraints

- 抓取接触与放置接触必须等待新鲜反馈和最终停稳。
- 有关节转运候选时，抓取抬升必须先到位再读取实时关节状态。
- 最后一步放置抬升必须等待完成。
- 已接受部分轨迹后的提交失败必须请求控制器 STOP，吸盘状态不被失败处理自动改变。
- 保留用户当前 `src/letbe/config/app.yaml` 中与本任务无关的本地修改。

---

### Task 1: 执行时序策略

**Files:**
- Modify: `src/letbe/include/letbe/motion_sequence.h`
- Modify: `src/letbe/src/motion_sequence.cpp`
- Test: `src/letbe/test/test_motion_sequence.cpp`

**Interfaces:**
- Produces: `PreparedPickPlaceStep::wait_for_pick_lift` 与 `wait_for_place_lift`。

- [ ] 写失败测试，断言流水纯笛卡尔使用 `pose2:queue` 和 `pose5:queue`。
- [ ] 写失败测试，断言有关节候选时抓取抬升为 `pose2:wait`，末步放置抬升为 `pose5:wait`。
- [ ] 运行 `catkin_make run_tests_letbe_gtest_test_motion_sequence` 并确认测试因缺少策略字段失败。
- [ ] 在 `ExecutePreparedStep` 中只按准备好的策略传递 wait 参数。
- [ ] 重跑目标测试并确认通过。

### Task 2: 一次性安全尾段授权

**Files:**
- Create: `src/letbe/include/letbe/pipeline_start_gate.h`
- Create: `src/letbe/src/pipeline_start_gate.cpp`
- Create: `src/letbe/test/test_pipeline_start_gate.cpp`
- Modify: `src/letbe/CMakeLists.txt`

**Interfaces:**
- Produces: `PipelineStartGate::AuthorizeQueuedTail()` 与 `PipelineStartGate::ValidateAndConsume(state, now_sec, feedback_timeout_sec)`。

- [ ] 写失败测试：空闲状态无令牌可开始；正常运动状态只有令牌可开始且只能消费一次。
- [ ] 写失败测试：反馈缺失、陈旧、控制器错误及非 1/2 状态均拒绝。
- [ ] 运行目标测试并确认缺少实现而失败。
- [ ] 用互斥保护的一次性布尔授权实现最小状态机。
- [ ] 重跑目标测试并确认通过。

### Task 3: 服务与 planner 集成

**Files:**
- Modify: `src/letbe/srv/Move_once.srv`
- Modify: `src/letbe/src/planner_node.cpp`
- Modify: `src/letbe/src/move_service_node.cpp`
- Modify: `src/letbe/include/letbe/runtime_config.h`
- Modify: `src/letbe/src/runtime_config.cpp`
- Modify: `src/letbe/config/app.yaml`

**Interfaces:**
- Consumes: `continue_pipeline`、流水总开关、`PipelineStartGate`。
- Produces: 末步真实完成语义及下一步安全追加能力。

- [ ] 先扩展现有配置测试，要求 `move_service/pipelined_execution_enabled` 默认与 YAML 加载一致，并运行确认失败。
- [ ] 添加配置字段和 ROS 参数加载。
- [ ] planner 遍历时只对非末步设置 `continue_pipeline=true`。
- [ ] move service 根据总开关、候选是否为空、末步生成两个等待策略。
- [ ] 成功排队非末步放置抬升后授权一次安全尾段；下一请求通过 gate 校验。
- [ ] 跟踪当前请求是否已有命令被接受，后续传输未知或拒绝时调用 `set_state=4`。
- [ ] 重跑 motion、config、planning client 相关测试。

### Task 4: 前端配置与计时

**Files:**
- Modify: `src/letbe/src/runtime_config_writer.cpp`
- Modify: `src/letbe/src/calibration_ui_node.cpp`
- Modify: `src/letbe/web/calibration_ui/run.js`
- Modify: `src/letbe/test/test_runtime_config_writer.cpp`
- Modify: `src/letbe/test/test_run_ui_logic.js`
- Modify: `docs/07-motion-and-j6.md`
- Modify: `docs/08-operation.md`
- Modify: `docs/09-safety.md`

**Interfaces:**
- Produces: “运动执行 / 快速流水执行”布尔配置项和可区分 strict/pipelined 的日志。

- [ ] 写配置写回与 UI 逻辑失败测试。
- [ ] 将总开关加入允许写回字段、配置 JSON 和前端字段定义。
- [ ] 记录执行策略及 pick、transfer、place-tail 段耗时。
- [ ] 更新操作和安全边界文档。
- [ ] 运行 writer、UI 与公共仓库契约测试。

### Task 5: 全量验证

**Files:**
- Verify only.

- [ ] 运行 `catkin_make -DCMAKE_BUILD_TYPE=Release`。
- [ ] 运行 `catkin_make run_tests`。
- [ ] 运行 `catkin_test_results build/test_results` 并确认 0 failures、0 errors。
- [ ] 检查 `git diff --check`、`git status --short`，确认没有覆盖用户原有配置修改。
- [ ] 给出分行启动命令、纯笛卡尔首轮测试配置和必须出现的日志关键字。
