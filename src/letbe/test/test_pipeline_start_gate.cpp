#include <gtest/gtest.h>

#include <limits>

#include "letbe/pipeline_start_gate.h"

namespace {

letbe::RobotStateSnapshot ValidState(int state_value = 2) {
  letbe::RobotStateSnapshot state;
  state.available = true;
  state.state = state_value;
  state.error = 0;
  state.received_at_sec = 10.0;
  return state;
}

TEST(PipelineStartGateTest, IdleRobotStartsWithoutAuthorization) {
  letbe::PipelineStartGate gate;

  const letbe::MotionResult result =
      gate.ValidateAndConsume(ValidState(2), 10.1, 1.0);

  EXPECT_TRUE(result.ok) << result.message;
}

TEST(PipelineStartGateTest, AuthorizedQueuedTailAllowsOneMovingStart) {
  letbe::PipelineStartGate gate;
  gate.AuthorizeQueuedTail();
  bool continued_queued_tail = false;

  const letbe::MotionResult first =
      gate.ValidateAndConsume(ValidState(1), 10.1, 1.0,
                              &continued_queued_tail);
  const letbe::MotionResult second =
      gate.ValidateAndConsume(ValidState(1), 10.2, 1.0);

  EXPECT_TRUE(first.ok) << first.message;
  EXPECT_TRUE(continued_queued_tail);
  EXPECT_FALSE(second.ok);
  EXPECT_EQ(letbe::MotionErrorCode::kUnsafeState, second.code);
}

TEST(PipelineStartGateTest, InvalidFeedbackConsumesAuthorization) {
  letbe::PipelineStartGate gate;
  gate.AuthorizeQueuedTail();
  letbe::RobotStateSnapshot stale = ValidState(1);
  stale.received_at_sec = 8.0;
  bool continued_queued_tail = false;

  const letbe::MotionResult stale_result =
      gate.ValidateAndConsume(stale, 10.1, 1.0, &continued_queued_tail);
  const letbe::MotionResult retry_result =
      gate.ValidateAndConsume(ValidState(1), 10.2, 1.0);

  EXPECT_EQ(letbe::MotionErrorCode::kFeedbackStale, stale_result.code);
  EXPECT_TRUE(continued_queued_tail);
  EXPECT_EQ(letbe::MotionErrorCode::kUnsafeState, retry_result.code);
}

TEST(PipelineStartGateTest, RejectsMissingErroredAndUnexpectedState) {
  letbe::PipelineStartGate gate;
  letbe::RobotStateSnapshot missing;
  letbe::RobotStateSnapshot errored = ValidState(1);
  errored.error = 17;
  letbe::RobotStateSnapshot paused = ValidState(3);

  EXPECT_EQ(letbe::MotionErrorCode::kFeedbackMissing,
            gate.ValidateAndConsume(missing, 10.1, 1.0).code);
  EXPECT_EQ(letbe::MotionErrorCode::kRobotError,
            gate.ValidateAndConsume(errored, 10.1, 1.0).code);
  EXPECT_EQ(letbe::MotionErrorCode::kUnsafeState,
            gate.ValidateAndConsume(paused, 10.1, 1.0).code);
}

TEST(PipelineStartGateTest, RejectsNonFiniteFeedback) {
  letbe::PipelineStartGate gate;
  letbe::RobotStateSnapshot state = ValidState(2);
  state.pose[0] = std::numeric_limits<double>::quiet_NaN();

  const letbe::MotionResult result =
      gate.ValidateAndConsume(state, 10.1, 1.0);

  EXPECT_EQ(letbe::MotionErrorCode::kUnsafeState, result.code);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
