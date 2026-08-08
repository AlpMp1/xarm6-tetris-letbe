#include <gtest/gtest.h>

#include "letbe/motion_result.h"

namespace {

using letbe::MotionErrorCode;
using letbe::ToString;

TEST(MotionResultTest, GivesEveryErrorCodeAStableName) {
  EXPECT_STREQ(ToString(MotionErrorCode::kNone), "none");
  EXPECT_STREQ(ToString(MotionErrorCode::kTransport), "transport");
  EXPECT_STREQ(ToString(MotionErrorCode::kControllerRejected),
               "controller_rejected");
  EXPECT_STREQ(ToString(MotionErrorCode::kFeedbackMissing),
               "feedback_missing");
  EXPECT_STREQ(ToString(MotionErrorCode::kFeedbackStale), "feedback_stale");
  EXPECT_STREQ(ToString(MotionErrorCode::kRobotError), "robot_error");
  EXPECT_STREQ(ToString(MotionErrorCode::kTimeout), "timeout");
  EXPECT_STREQ(ToString(MotionErrorCode::kHardJ6Limit), "hard_j6_limit");
  EXPECT_STREQ(ToString(MotionErrorCode::kInvalidTarget), "invalid_target");
  EXPECT_STREQ(ToString(MotionErrorCode::kUnsafeState), "unsafe_state");
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
