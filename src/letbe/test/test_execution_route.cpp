#include <gtest/gtest.h>

#include "letbe/execution_route.h"

TEST(ExecutionRouteTest, DryRunNeverPreparesHardwareMotion) {
  letbe::TransferMotionConfig transfer;
  transfer.enabled = true;
  EXPECT_EQ(letbe::SelectExecutionRoute(true, transfer),
            letbe::ExecutionRoute::kDryRun);
}

TEST(ExecutionRouteTest, DisabledTransferUsesImmediateLegacyExecution) {
  letbe::TransferMotionConfig transfer;
  transfer.enabled = false;
  EXPECT_EQ(letbe::SelectExecutionRoute(false, transfer),
            letbe::ExecutionRoute::kLegacyImmediate);
}

TEST(ExecutionRouteTest, EnabledTransferPreparesThenWaitsForApproval) {
  letbe::TransferMotionConfig transfer;
  transfer.enabled = true;
  EXPECT_EQ(letbe::SelectExecutionRoute(false, transfer),
            letbe::ExecutionRoute::kPrepareAndAuthorize);
}

TEST(ExecutionRouteTest, ExecutorIgnoresCandidatesWhenMasterSwitchIsOff) {
  EXPECT_FALSE(letbe::JointTransferRequested(false, 3));
  EXPECT_FALSE(letbe::JointTransferRequested(true, 0));
  EXPECT_TRUE(letbe::JointTransferRequested(true, 3));
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
