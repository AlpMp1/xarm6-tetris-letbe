#pragma once

#include <mutex>
#include <string>

#include "letbe/runtime_config.h"

namespace letbe {

bool ManualExecutionApprovalRequired(
    bool dry_run, const TransferMotionConfig& transfer);

struct ExecutionAuthorizationResult {
  bool accepted = false;
  std::string message;
};

class ExecutionApprovalGate {
 public:
  void Begin(bool manual_approval_required);
  void MarkPreparationComplete();
  ExecutionAuthorizationResult TryAuthorize();
  bool ConsumeReady();

  bool awaiting() const;
  bool authorized() const;

 private:
  enum class State {
    kIdle,
    kPlanning,
    kAutomaticReady,
    kAwaitingAuthorization,
    kAuthorized,
    kConsumed,
  };

  mutable std::mutex mutex_;
  State state_ = State::kIdle;
  bool manual_approval_required_ = false;
};

}  // namespace letbe
