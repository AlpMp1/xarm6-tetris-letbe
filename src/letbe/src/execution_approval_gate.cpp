#include "letbe/execution_approval_gate.h"

namespace letbe {

bool ManualExecutionApprovalRequired(
    bool dry_run, const J6ControlConfig& j6,
    const TransferMotionConfig& transfer) {
  if (dry_run) {
    return false;
  }
  return j6.continuity_enabled ||
         (transfer.enabled && transfer.mode == "joint_ik");
}

void ExecutionApprovalGate::Begin(bool manual_approval_required) {
  std::lock_guard<std::mutex> lock(mutex_);
  manual_approval_required_ = manual_approval_required;
  state_ = State::kPlanning;
}

void ExecutionApprovalGate::MarkPreflightComplete() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != State::kPlanning) {
    return;
  }
  state_ = manual_approval_required_ ? State::kAwaitingAuthorization
                                     : State::kAutomaticReady;
}

ExecutionAuthorizationResult ExecutionApprovalGate::TryAuthorize() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != State::kAwaitingAuthorization) {
    return {false, "execution is not awaiting authorization"};
  }
  state_ = State::kAuthorized;
  return {true, "execution authorized"};
}

bool ExecutionApprovalGate::ConsumeReady() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != State::kAutomaticReady && state_ != State::kAuthorized) {
    return false;
  }
  state_ = State::kConsumed;
  return true;
}

bool ExecutionApprovalGate::awaiting() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_ == State::kAwaitingAuthorization;
}

bool ExecutionApprovalGate::authorized() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_ == State::kAuthorized;
}

}  // namespace letbe
