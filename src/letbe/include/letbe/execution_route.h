#pragma once

#include <cstddef>

#include "letbe/runtime_config.h"

namespace letbe {

enum class ExecutionRoute {
  kDryRun,
  kLegacyImmediate,
  kPrepareAndAuthorize,
};

ExecutionRoute SelectExecutionRoute(bool dry_run,
                                    const TransferMotionConfig& transfer);

bool JointTransferRequested(bool transfer_enabled,
                            std::size_t candidate_count);

}  // namespace letbe
