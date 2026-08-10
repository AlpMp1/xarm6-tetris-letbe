#include <gtest/gtest.h>

#include "letbe/preflight_attempt_latch.h"

TEST(PreflightAttemptLatchTest, AllowsOnlyOneAttemptUntilReset) {
  letbe::PreflightAttemptLatch latch;

  EXPECT_FALSE(latch.attempted());
  EXPECT_TRUE(latch.TryBegin());
  EXPECT_TRUE(latch.attempted());
  EXPECT_FALSE(latch.TryBegin());

  latch.Reset();
  EXPECT_FALSE(latch.attempted());
  EXPECT_TRUE(latch.TryBegin());
}

TEST(PreflightAttemptLatchTest, FailedAttemptBlocksFramesUntilReset) {
  letbe::PreflightAttemptLatch latch;

  EXPECT_TRUE(latch.ShouldProcessFrame());
  ASSERT_TRUE(latch.TryBegin());
  latch.MarkFailed();

  EXPECT_TRUE(latch.failed());
  EXPECT_FALSE(latch.ShouldProcessFrame());
  EXPECT_FALSE(latch.TryBegin());

  latch.Reset();
  EXPECT_FALSE(latch.failed());
  EXPECT_TRUE(latch.ShouldProcessFrame());
  EXPECT_TRUE(latch.TryBegin());
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
