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

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
