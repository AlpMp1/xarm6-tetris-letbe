#include <gtest/gtest.h>

#include <map>
#include <vector>

#include "letbe/vision_pipeline.h"

namespace letbe {
namespace {

Target MakeTarget(bool attempted = true,
                  bool success = true,
                  TopFaceFailureCode failure_code = TopFaceFailureCode::kNone) {
  Target target;
  target.top_face.attempted = attempted;
  target.top_face.success = success;
  target.top_face.failure_code = failure_code;
  return target;
}

std::map<PieceColor, std::vector<Target>> MakeTargetMap(
    int targets_per_managed_color) {
  std::map<PieceColor, std::vector<Target>> targets_by_color;
  for (PieceColor color : ManagedPieceColors()) {
    targets_by_color[color] =
        std::vector<Target>(static_cast<std::size_t>(targets_per_managed_color),
                            MakeTarget());
  }
  return targets_by_color;
}

TEST(VisionExecutionGateTest, PassesOnlyWhenExpectedCountAndEveryTargetRefined) {
  auto targets_by_color = MakeTargetMap(5);
  targets_by_color[PieceColor::WHITE].push_back(
      MakeTarget(true, false, TopFaceFailureCode::kInvalidInput));

  const VisionGateSummary summary =
      EvaluateVisionExecutionGate(targets_by_color, 35, true);

  EXPECT_TRUE(summary.ready);
  EXPECT_EQ(summary.expected_targets, 35);
  EXPECT_EQ(summary.total_targets, 35);
  EXPECT_EQ(summary.refinement_attempted, 35);
  EXPECT_EQ(summary.refinement_succeeded, 35);
  EXPECT_EQ(summary.refinement_failed, 0);
  EXPECT_TRUE(summary.block_reason.empty());
}

TEST(VisionExecutionGateTest, BlocksOneFailedTargetEvenWhenCountIsThirtyFive) {
  auto targets_by_color = MakeTargetMap(5);
  targets_by_color[PieceColor::RED][4] =
      MakeTarget(true, false, TopFaceFailureCode::kAreaRatioInvalid);

  const VisionGateSummary summary =
      EvaluateVisionExecutionGate(targets_by_color, 35, true);

  EXPECT_EQ(summary.total_targets, 35);
  EXPECT_FALSE(summary.ready);
  EXPECT_EQ(summary.refinement_attempted, 35);
  EXPECT_EQ(summary.refinement_succeeded, 34);
  EXPECT_EQ(summary.refinement_failed, 1);
}

TEST(VisionExecutionGateTest, BlocksIncompleteCount) {
  auto targets_by_color = MakeTargetMap(5);
  targets_by_color[PieceColor::BROWN].pop_back();
  targets_by_color[PieceColor::YELLOW][0] =
      MakeTarget(true, false, TopFaceFailureCode::kHsvMaskEmpty);

  const VisionGateSummary summary =
      EvaluateVisionExecutionGate(targets_by_color, 35, true);

  EXPECT_FALSE(summary.ready);
  EXPECT_EQ(summary.expected_targets, 35);
  EXPECT_EQ(summary.total_targets, 34);
  EXPECT_EQ(summary.refinement_attempted, 34);
  EXPECT_EQ(summary.refinement_succeeded, 33);
  EXPECT_EQ(summary.refinement_failed, 1);
  EXPECT_EQ(summary.block_reason, "TARGET_COUNT_MISMATCH:34/35");
}

TEST(VisionExecutionGateTest, BlocksDisabledRefinement) {
  auto targets_by_color = MakeTargetMap(5);
  targets_by_color[PieceColor::RED].pop_back();

  const VisionGateSummary summary =
      EvaluateVisionExecutionGate(targets_by_color, 35, false);

  EXPECT_FALSE(summary.ready);
  EXPECT_EQ(summary.expected_targets, 35);
  EXPECT_EQ(summary.total_targets, 34);
  EXPECT_EQ(summary.refinement_attempted, 34);
  EXPECT_EQ(summary.refinement_succeeded, 34);
  EXPECT_EQ(summary.refinement_failed, 0);
  EXPECT_EQ(summary.block_reason, "TOP_FACE_REFINEMENT_DISABLED");
}

TEST(VisionExecutionGateTest, ReportsFailureColorAndCode) {
  auto targets_by_color = MakeTargetMap(5);
  targets_by_color[PieceColor::GREEN][3] =
      MakeTarget(true, false, TopFaceFailureCode::kCodeDecodeFailed);
  targets_by_color[PieceColor::BROWN][0] =
      MakeTarget(true, false, TopFaceFailureCode::kMultipleComponents);

  const VisionGateSummary summary =
      EvaluateVisionExecutionGate(targets_by_color, 35, true);

  EXPECT_FALSE(summary.ready);
  EXPECT_EQ(summary.refinement_attempted, 35);
  EXPECT_EQ(summary.refinement_succeeded, 33);
  EXPECT_EQ(summary.refinement_failed, 2);
  EXPECT_EQ(summary.block_reason,
            "TOP_FACE_REFINEMENT_FAILED:GREEN:CODE_DECODE_FAILED");
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
