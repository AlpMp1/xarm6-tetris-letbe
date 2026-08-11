#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "letbe/yaw_candidates.h"

namespace {

using letbe::AppConfig;
using letbe::PieceColor;
using letbe::PlacementStep;
using letbe::ReferencePointMode;
using letbe::YawPlacementCandidate;

constexpr double kPi = 3.14159265358979323846;

AppConfig StableConfig() {
  AppConfig config;
  config.strategy.reference_point_mode = ReferencePointMode::kStable;
  config.yaw_equivalence.place_yaw_equivalence_enabled = true;
  return config;
}

TEST(YawCandidatesTest, UsesOnlyGeometryValidEquivalencePeriods) {
  const AppConfig config = StableConfig();
  EXPECT_DOUBLE_EQ(letbe::EquivalencePeriodDeg(PieceColor::ORANGE, config),
                   90.0);
  EXPECT_DOUBLE_EQ(letbe::EquivalencePeriodDeg(PieceColor::RED, config),
                   180.0);
  EXPECT_DOUBLE_EQ(letbe::EquivalencePeriodDeg(PieceColor::GREEN, config),
                   180.0);
  EXPECT_DOUBLE_EQ(letbe::EquivalencePeriodDeg(PieceColor::BLUE, config),
                   180.0);
  EXPECT_DOUBLE_EQ(letbe::EquivalencePeriodDeg(PieceColor::YELLOW, config),
                   0.0);
  EXPECT_DOUBLE_EQ(letbe::EquivalencePeriodDeg(PieceColor::PURPLE, config),
                   0.0);
  EXPECT_DOUBLE_EQ(letbe::EquivalencePeriodDeg(PieceColor::BROWN, config),
                   0.0);
}

TEST(YawCandidatesTest, MirrorsNonCentralZSAnchorForHalfTurn) {
  const AppConfig config = StableConfig();
  PlacementStep placement;
  placement.board_x = 2.0;
  placement.board_y = 3.0;
  placement.center_board_x = 4.0;
  placement.center_board_y = 5.0;

  const std::vector<YawPlacementCandidate> candidates =
      letbe::GenerateYawPlacementCandidates(config, placement,
                                            PieceColor::GREEN, 0.0, 0.0);

  ASSERT_EQ(candidates.size(), 2u);
  const auto mirrored = std::find_if(
      candidates.begin(), candidates.end(), [](const auto& candidate) {
        return std::abs(std::abs(candidate.equivalence_delta_rad) - kPi) <
               1e-9;
      });
  ASSERT_NE(mirrored, candidates.end());
  EXPECT_NEAR(mirrored->place_board.x, 6.0, 1e-9);
  EXPECT_NEAR(mirrored->place_board.y, 7.0, 1e-9);
  EXPECT_TRUE(mirrored->place_reference_adjusted);
}

TEST(YawCandidatesTest, DoesNotInventEquivalenceForLOrTPieces) {
  const AppConfig config = StableConfig();
  PlacementStep placement;
  placement.board_x = 2.0;
  placement.board_y = 3.0;
  placement.center_board_x = 4.0;
  placement.center_board_y = 5.0;

  for (const PieceColor color :
       {PieceColor::YELLOW, PieceColor::PURPLE, PieceColor::BROWN}) {
    const auto candidates = letbe::GenerateYawPlacementCandidates(
        config, placement, color, 0.4, -0.2);
    ASSERT_EQ(candidates.size(), 1u) << letbe::PieceColorToString(color);
    EXPECT_FALSE(candidates.front().place_reference_adjusted);
    EXPECT_DOUBLE_EQ(candidates.front().place_board.x, placement.board_x);
    EXPECT_DOUBLE_EQ(candidates.front().place_board.y, placement.board_y);
  }
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
