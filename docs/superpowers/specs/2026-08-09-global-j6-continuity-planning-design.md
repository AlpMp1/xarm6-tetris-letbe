# Global J6 Continuity Planning Design

## Goal

Make a full required-task run complete whenever a safe motion solution exists, regardless of the detected block arrangement, without weakening the physical J6 hard-limit guard. Replace the current step-local greedy yaw selection with a bounded full-run search, freeze the accepted plan before motion, and expose one clear continuity master switch in the calibration UI.

## Confirmed Behaviour

`j6_control/continuity_enabled` remains the persisted configuration key and becomes the user-facing **连续角总开关**. Reusing the existing key avoids a second source of truth.

When the switch is enabled:

- generate and consider every semantic equivalent-yaw candidate;
- plan all commands as one run rather than committing greedily one step at a time;
- consider a pre-pick unwind only while the tool is empty and at the configured safe height;
- prefer high-level `joint_ik` transfer, but fall back to Cartesian transfer for only the step whose joint transfer is unsafe;
- freeze selected yaw, unwind choice, and transfer mode before the first robot motion.

When the switch is disabled:

- use only the legacy yaw candidate;
- do not perform automatic unwind even if `auto_unwind_enabled` remains stored as true;
- leave high-level transfer controlled independently by `transfer_motion/enabled` and `transfer_motion/mode`;
- continue enforcing planning limits, physical hard limits, fresh joint feedback, and arrival monitoring.

The hard-limit guard is never controlled by the continuity master switch. A formally impossible or controller-unreachable run must still stop safely rather than cross a configured physical boundary.

## Root Cause Addressed

The existing planner builds kinematic candidates and immediately selects the locally best candidate for each step. It cannot revisit an earlier choice. In the captured failure, steps 1 through 24 passed, while every step-25 candidate was outside the configured corridor from the accumulated state. The planner then rejected the entire run and retried from the next camera frame.

This is a planning defect rather than a failed unwind motor command: execution never reached the first motion. A threshold-only early-unwind patch would move the failure but would not remove the greedy dependency on the current arrangement.

## Planning Architecture

### Search state

Each search state represents the end of one complete pick/place command and contains:

- next command index;
- predicted six-joint state and end pose;
- concrete commands selected so far;
- per-step semantic candidate index;
- per-step transfer mode (`joint_ik` or `cartesian`);
- whether a pre-pick unwind is required;
- accumulated cost and maximum distance of J6 from its configured centre.

Only end-of-command states enter the next layer. An unwind transition resets predicted J6 to `unwind_target_deg` without rewriting J1 through J5.

### State expansion

For each state and command, expansion considers:

1. every equivalent-yaw candidate when continuity is enabled, otherwise only the legacy candidate;
2. the state as-is and, when enabled and safe, a pre-pick unwind state;
3. `joint_ik` transfer when configured, plus a Cartesian fallback candidate when `fallback_before_pick` is enabled;
4. the complete sampled pick/place path, not only its final J6 value.

Candidate generation continues to use controller IK/FK and the existing wrist-branch verification. A transition is discarded if it contains non-finite feedback, reaches the hard limit, leaves the planning corridor, violates the J1-J5 jump bound, fails controller path checking when enabled, or requires an unwind while carrying.

### Bounded global search

Use deterministic beam search, not an external motion-planning dependency. At each command layer, rank states lexicographically by:

1. complete safe feasibility;
2. number of Cartesian fallbacks;
3. number of unwinds;
4. maximum absolute J6 distance from centre;
5. accumulated J6 travel;
6. accumulated all-joint travel;
7. stable semantic-candidate order for deterministic ties.

Keep a small configurable or compile-time bounded beam and deduplicate states with equivalent command index, transfer mode, and quantized terminal joint state. This explores earlier choices while keeping the number of controller IK calls bounded for 34 commands.

Before returning failure, retain the deepest reached layer and its rejection reasons so the operator sees the actual blocking step. No hard-limit or jump check may be relaxed to obtain a complete plan.

## Frozen Execution Plan

Preflight returns a full immutable run plan containing concrete commands, semantic yaw selections, unwind flags, and per-step transfer modes. The executor consumes that exact plan.

Live feedback is still checked before every step. Feedback may reject execution, but it must not silently choose a different equivalent angle. If deviation makes the frozen transition unsafe, stop before suction where possible; while carrying, retain vacuum and stop without attempting an unwind.

The camera callback must latch the accepted run before motion. A preflight failure must also latch one failure result for the current request, so new image frames do not start identical full-run searches. A new explicit run request clears the latch.

## High-Level Transfer Fallback

High-level transfer and continuity remain independently switchable. When high-level transfer is enabled and set to `joint_ik`, each step first tries the verified joint path. If that path is unsafe or unavailable before suction and `fallback_before_pick` is enabled, the frozen step uses the existing Cartesian transfer instead. Later steps continue trying `joint_ik`.

There is no fallback after suction based on a newly discovered error. Both alternatives must be evaluated and chosen during full-run preflight.

## User Interface

Rename the existing `j6_control/continuity_enabled` field label to **连续角总开关** and explain that it controls equivalent-angle selection, full-run continuity planning, and automatic unwind. When it is off, visually disable the automatic-unwind controls while retaining their saved values.

The J6 panel reports one of:

- `连续角已关闭（硬限位保护开启）`;
- `整轮预检中：N/34`;
- `整轮预检通过：X 次解缠，Y 次笛卡尔回退`;
- `整轮预检失败：第 N 步，原因`.

Formal-run availability continues to depend on `j6_control/safety_enabled`, not on continuity being enabled. Turning continuity off is allowed but does not permit turning off required safety monitoring.

## Failure Handling

- Missing or stale joint feedback rejects preflight once with a visible reason.
- No safe full-run path rejects before the first motion and identifies the deepest failing command.
- A controller failure during execution stops without selecting a new semantic candidate.
- An unwind timeout stops the state machine and does not retry automatically.
- A transfer failure while carrying stops and preserves suction; Cartesian fallback is a preflight decision only.
- Hard-limit feedback remains an immediate failure in every mode.

## Verification

Automated tests must cover:

1. a regression fixture in which greedy selection dead-ends at a later step but global search succeeds by changing an earlier candidate or inserting an earlier unwind;
2. a run requiring multiple safe unwinds without ever unwinding while carrying;
3. one unsafe `joint_ik` step falling back to Cartesian while later steps still use `joint_ik`;
4. continuity disabled selecting only legacy yaw and suppressing unwind while hard-limit validation remains active;
5. deterministic plans for identical inputs;
6. randomized candidate arrangements where every successful plan keeps every sampled J6 strictly inside the configured hard limit and planning corridor;
7. preflight success and failure latching against subsequent camera frames;
8. API persistence and frontend dependency behaviour for the master switch;
9. existing wrist-branch, runtime-configuration, move-service, and frontend test suites.

Real-arm validation proceeds in stages: offline fixtures, controller check-only paths, empty-tool execution at reduced speed, a short pick/place subset, and finally a full required run. A full real run is the final validation of high-level transfer; unit tests alone cannot establish physical clearance.

## Scope Boundaries

This change does not alter vision, calibration, board strategy, target placement, vacuum sequencing, physical J6 limit values, or the meaning of the high-level transfer master switch. It does not introduce MoveIt or a general collision planner. It improves selection among paths already representable and verifiable by the current xArm controller integration.
