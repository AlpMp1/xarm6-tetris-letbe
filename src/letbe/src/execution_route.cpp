#include "letbe/execution_route.h"

namespace letbe {

ExecutionRoute SelectExecutionRoute(bool dry_run,
                                    const TransferMotionConfig& transfer) {
  if (dry_run) {
    return ExecutionRoute::kDryRun;
  }
  return transfer.enabled ? ExecutionRoute::kPrepareAndAuthorize
                          : ExecutionRoute::kLegacyImmediate;
}

bool JointTransferRequested(bool transfer_enabled,
                            std::size_t candidate_count) {
  return transfer_enabled && candidate_count > 0;
}

}  // namespace letbe
