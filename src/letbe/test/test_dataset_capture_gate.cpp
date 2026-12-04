#include <gtest/gtest.h>

#include <limits>

#include "letbe/dataset_capture_gate.h"

namespace letbe {
namespace {

TEST(DatasetCaptureGateTest, RequiresBothNewFramesAndElapsedTime) {
  DatasetCaptureGate gate({10, 0.8, 1.0});
  gate.MarkParametersChanged(100, 5.0);

  const CaptureReadiness too_few_frames =
      gate.Observe({109, 5.80, 5.80, true, false});
  EXPECT_FALSE(too_few_frames.ready);
  EXPECT_EQ(too_few_frames.code, "camera_settling");
  EXPECT_EQ(too_few_frames.new_frames, 9U);

  const CaptureReadiness too_little_time =
      gate.Observe({110, 5.79, 5.79, true, false});
  EXPECT_FALSE(too_little_time.ready);
  EXPECT_EQ(too_little_time.code, "camera_settling");
  EXPECT_EQ(too_little_time.new_frames, 10U);

  const CaptureReadiness ready =
      gate.Observe({110, 5.80, 5.80, true, false});
  EXPECT_TRUE(ready.ready);
  EXPECT_EQ(ready.code, "ready");
  EXPECT_EQ(ready.new_frames, 10U);
  EXPECT_NEAR(ready.settle_elapsed_sec, 0.8, 1e-9);
}

TEST(DatasetCaptureGateTest, RejectsMissingStaleUnverifiedAndBusyStatesInOrder) {
  DatasetCaptureGate gate({10, 0.8, 1.0});

  EXPECT_EQ(gate.Observe({0, 0.0, 2.0, false, true}).code, "no_frame");
  EXPECT_EQ(gate.Observe({1, 1.0, 2.1, false, true}).code, "stale_frame");
  EXPECT_EQ(gate.Observe({1, 2.0, 2.0, false, true}).code,
            "camera_settings_unverified");
  EXPECT_EQ(gate.Observe({1, 2.0, 2.0, true, true}).code,
            "save_in_progress");
}

TEST(DatasetCaptureGateTest, RejectsInvalidTimestampsAsStaleFrames) {
  DatasetCaptureGate gate({0, 0.0, 1.0});

  EXPECT_EQ(gate.Observe({1, -1.0, 2.0, true, false}).code, "stale_frame");
  EXPECT_EQ(gate.Observe({1, 3.0, 2.0, true, false}).code, "stale_frame");
  EXPECT_EQ(gate.Observe({1, std::numeric_limits<double>::quiet_NaN(), 2.0,
                          true, false})
                .code,
            "stale_frame");
}

TEST(DatasetCaptureGateTest, SaturatesGenerationDifferenceAfterRestart) {
  DatasetCaptureGate gate({10, 0.8, 1.0});
  gate.MarkParametersChanged(100, 1.0);

  const CaptureReadiness restarted =
      gate.Observe({3, 2.0, 2.0, true, false});
  EXPECT_FALSE(restarted.ready);
  EXPECT_EQ(restarted.code, "camera_settling");
  EXPECT_EQ(restarted.new_frames, 0U);
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
