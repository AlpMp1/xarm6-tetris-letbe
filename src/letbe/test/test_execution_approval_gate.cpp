#include <gtest/gtest.h>

#include <string>

#include "letbe/execution_approval_gate.h"

namespace {

TEST(ExecutionApprovalGateTest, EnhancedRealRunRequiresManualApproval) {
  letbe::J6ControlConfig j6;
  letbe::TransferMotionConfig transfer;

  j6.continuity_enabled = true;
  EXPECT_TRUE(letbe::ManualExecutionApprovalRequired(false, j6, transfer));

  j6.continuity_enabled = false;
  transfer.enabled = true;
  transfer.mode = "joint_ik";
  EXPECT_TRUE(letbe::ManualExecutionApprovalRequired(false, j6, transfer));

  transfer.mode = "cartesian";
  EXPECT_FALSE(letbe::ManualExecutionApprovalRequired(false, j6, transfer));
  EXPECT_FALSE(letbe::ManualExecutionApprovalRequired(true, j6, transfer));
}

TEST(ExecutionApprovalGateTest, ManualRunWaitsThenConsumesOneAuthorization) {
  letbe::ExecutionApprovalGate gate;
  gate.Begin(true);

  EXPECT_FALSE(gate.awaiting());
  EXPECT_FALSE(gate.ConsumeReady());
  const auto early = gate.TryAuthorize();
  EXPECT_FALSE(early.accepted);

  gate.MarkPreflightComplete();
  EXPECT_TRUE(gate.awaiting());
  EXPECT_FALSE(gate.ConsumeReady());

  const auto accepted = gate.TryAuthorize();
  EXPECT_TRUE(accepted.accepted) << accepted.message;
  EXPECT_TRUE(gate.authorized());
  EXPECT_TRUE(gate.ConsumeReady());
  EXPECT_FALSE(gate.ConsumeReady());
  EXPECT_FALSE(gate.TryAuthorize().accepted);
}

TEST(ExecutionApprovalGateTest, NewRunCannotReusePreviousAuthorization) {
  letbe::ExecutionApprovalGate gate;
  gate.Begin(true);
  gate.MarkPreflightComplete();
  ASSERT_TRUE(gate.TryAuthorize().accepted);
  ASSERT_TRUE(gate.ConsumeReady());

  gate.Begin(true);
  gate.MarkPreflightComplete();
  EXPECT_TRUE(gate.awaiting());
  EXPECT_FALSE(gate.authorized());
  EXPECT_FALSE(gate.ConsumeReady());
}

TEST(ExecutionApprovalGateTest, AutomaticRunIsReadyAfterPreflightOnlyOnce) {
  letbe::ExecutionApprovalGate gate;
  gate.Begin(false);

  EXPECT_FALSE(gate.ConsumeReady());
  gate.MarkPreflightComplete();
  EXPECT_FALSE(gate.awaiting());
  EXPECT_TRUE(gate.ConsumeReady());
  EXPECT_FALSE(gate.ConsumeReady());
  EXPECT_FALSE(gate.TryAuthorize().accepted);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
