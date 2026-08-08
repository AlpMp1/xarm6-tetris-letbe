#include <gtest/gtest.h>

#include <array>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "letbe/runtime_config.h"
#include "letbe/strategy.h"
#include "letbe/types.h"

namespace letbe {
namespace {

struct TestCell {
  int dx = 0;
  int dy = 0;
};

using TestPieces = std::array<std::vector<std::array<TestCell, 4>>, 7>;

std::string TemplatePath() {
  const std::vector<std::filesystem::path> candidates = {
      "/home/lhy/xarm_ws/src/letbe/data/t.txt",
      "/home/lhy/xarm_ws/src/letbe/letbe/data/t.txt",
      "../src/letbe/data/t.txt",
  };
  for (const std::filesystem::path& candidate : candidates) {
    if (std::filesystem::exists(candidate)) {
      return candidate.string();
    }
  }
  return candidates.front().string();
}

std::string PlanPath() {
  const std::vector<std::filesystem::path> candidates = {
      "/home/lhy/xarm_ws/src/letbe/data/required_color_diversity_optimal_plan.txt",
      "/home/lhy/xarm_ws/src/letbe/letbe/data/required_color_diversity_optimal_plan.txt",
      "../src/letbe/data/required_color_diversity_optimal_plan.txt",
  };
  for (const std::filesystem::path& candidate : candidates) {
    if (std::filesystem::exists(candidate)) {
      return candidate.string();
    }
  }
  return candidates.front().string();
}

std::string Trim(const std::string& input) {
  const auto first = input.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = input.find_last_not_of(" \t\r\n");
  return input.substr(first, last - first + 1);
}

bool NextNonEmptyLine(std::istream& input, std::string* line) {
  while (std::getline(input, *line)) {
    *line = Trim(*line);
    if (!line->empty()) {
      return true;
    }
  }
  return false;
}

TestPieces LoadTestPieces(const std::string& path) {
  std::ifstream input(path);
  EXPECT_TRUE(input.is_open()) << path;
  TestPieces pieces;
  std::string line;
  for (size_t piece_index = 0; piece_index < pieces.size(); ++piece_index) {
    EXPECT_TRUE(NextNonEmptyLine(input, &line));
    if (line.rfind("====", 0) != 0) {
      ADD_FAILURE() << "invalid piece header: " << line;
      return pieces;
    }
    const int orientation_count = std::stoi(line.substr(4));
    pieces[piece_index].clear();
    for (int orientation_index = 0; orientation_index < orientation_count;
         ++orientation_index) {
      std::array<TestCell, 4> cells{};
      for (int cell_index = 0; cell_index < 4; ++cell_index) {
        EXPECT_TRUE(NextNonEmptyLine(input, &line));
        std::istringstream iss(line);
        int suck = 0;
        EXPECT_TRUE(iss >> cells[static_cast<size_t>(cell_index)].dx >>
                    cells[static_cast<size_t>(cell_index)].dy >> suck);
      }
      pieces[piece_index].push_back(cells);
    }
  }
  return pieces;
}

std::array<int, 7> FixedRequiredCounts() {
  std::array<int, 7> counts{};
  counts.fill(5);
  return counts;
}

StrategyConfig SupportFirstConfig() {
  StrategyConfig config;
  config.reference_point_mode = ReferencePointMode::kStable;
  config.required_mode = "support_first";
  config.required_min_colors_per_row = 4;
  config.required_precomputed_plan_path = PlanPath();
  return config;
}

StrategyConfig PrecomputedConfig() {
  StrategyConfig config = SupportFirstConfig();
  config.required_mode = "precomputed_color_diversity";
  config.required_verify_precomputed_plan = true;
  config.required_fallback_to_support_first = false;
  return config;
}

int ColorDiversityScore(const std::vector<PlacementStep>& placements,
                        const TestPieces& pieces,
                        int min_colors_per_row,
                        std::array<int, 14>* row_distinct_out) {
  std::array<std::set<int>, 14> row_colors;
  for (const PlacementStep& placement : placements) {
    const int id = PieceColorToIndex(placement.color);
    EXPECT_GE(id, 0);
    EXPECT_LT(id, static_cast<int>(pieces.size()));
    if (id < 0 || id >= static_cast<int>(pieces.size()) ||
        placement.way < 0 ||
        placement.way >=
            static_cast<int>(pieces[static_cast<size_t>(id)].size())) {
      ADD_FAILURE() << "invalid placement color/way";
      continue;
    }
    const auto& orientation =
        pieces[static_cast<size_t>(id)][static_cast<size_t>(placement.way)];
    for (const TestCell& cell : orientation) {
      const int x = placement.anchor_x + cell.dx;
      if (x < 0 || x >= static_cast<int>(row_colors.size())) {
        ADD_FAILURE() << "row out of bounds: " << x;
        continue;
      }
      row_colors[static_cast<size_t>(x)].insert(id);
    }
  }

  int score = 0;
  std::array<int, 14> row_distinct{};
  for (size_t row = 0; row < row_colors.size(); ++row) {
    row_distinct[row] = static_cast<int>(row_colors[row].size());
    if (row_distinct[row] >= min_colors_per_row) {
      ++score;
    }
  }
  if (row_distinct_out != nullptr) {
    *row_distinct_out = row_distinct;
  }
  return score;
}

std::array<int, 7> UsedCounts(const std::vector<PlacementStep>& placements) {
  std::array<int, 7> used{};
  for (const PlacementStep& placement : placements) {
    const int id = PieceColorToIndex(placement.color);
    EXPECT_GE(id, 0);
    EXPECT_LT(id, static_cast<int>(used.size()));
    ++used[static_cast<size_t>(id)];
  }
  return used;
}

TEST(RequiredPrecomputedStrategyTest, SupportFirstModeKeepsRequiredPlanValid) {
  LegacyStrategySolver solver;
  std::string error;
  ASSERT_TRUE(solver.LoadTemplate(TemplatePath(), &error)) << error;

  std::vector<PlacementStep> placements;
  StrategyConfig config = SupportFirstConfig();
  ASSERT_TRUE(solver.Solve(FixedRequiredCounts(), config, &placements, &error))
      << error;

  EXPECT_EQ(placements.size(), 34U);
  EXPECT_TRUE(solver.ValidateSupportSequence(placements, &error)) << error;
  const auto used = UsedCounts(placements);
  for (int count : used) {
    EXPECT_LE(count, 5);
  }
}

TEST(RequiredPrecomputedStrategyTest,
     PrecomputedModeLoadsValidPlanAndImprovesOrMatchesScore) {
  LegacyStrategySolver solver;
  std::string error;
  ASSERT_TRUE(solver.LoadTemplate(TemplatePath(), &error)) << error;
  const TestPieces pieces = LoadTestPieces(TemplatePath());

  StrategyConfig support_config = SupportFirstConfig();
  std::vector<PlacementStep> support_first;
  ASSERT_TRUE(solver.Solve(FixedRequiredCounts(), support_config,
                           &support_first, &error))
      << error;
  const int support_score =
      ColorDiversityScore(support_first, pieces,
                          support_config.required_min_colors_per_row, nullptr);

  StrategyConfig precomputed_config = PrecomputedConfig();
  std::vector<PlacementStep> precomputed;
  ASSERT_TRUE(solver.Solve(FixedRequiredCounts(), precomputed_config,
                           &precomputed, &error))
      << error;

  EXPECT_EQ(precomputed.size(), 34U);
  EXPECT_TRUE(solver.ValidateSupportSequence(precomputed, &error)) << error;
  const auto used = UsedCounts(precomputed);
  for (int count : used) {
    EXPECT_LE(count, 5);
  }

  std::array<int, 14> row_distinct{};
  const int precomputed_score =
      ColorDiversityScore(precomputed, pieces,
                          precomputed_config.required_min_colors_per_row,
                          &row_distinct);
  EXPECT_GE(precomputed_score, support_score);
  EXPECT_EQ(precomputed_score, 14);
  const std::array<int, 14> expected_row_distinct{
      6, 6, 6, 6, 7, 6, 6, 5, 6, 6, 5, 5, 4, 4};
  EXPECT_EQ(row_distinct, expected_row_distinct);
}

TEST(RequiredPrecomputedStrategyTest, InvalidPrecomputedPlanCanFallback) {
  const std::filesystem::path bad_path =
      std::filesystem::temp_directory_path() /
      "letbe_bad_required_precomputed_plan.txt";
  {
    std::ofstream output(bad_path);
    output << "1 PURPLE 0 0 0\n";
  }

  LegacyStrategySolver solver;
  std::string error;
  ASSERT_TRUE(solver.LoadTemplate(TemplatePath(), &error)) << error;

  StrategyConfig config = PrecomputedConfig();
  config.required_precomputed_plan_path = bad_path.string();
  config.required_fallback_to_support_first = true;

  std::vector<PlacementStep> placements;
  EXPECT_TRUE(solver.Solve(FixedRequiredCounts(), config, &placements, &error))
      << error;
  EXPECT_EQ(placements.size(), 34U);
  EXPECT_TRUE(solver.ValidateSupportSequence(placements, &error)) << error;
}

TEST(RequiredPrecomputedStrategyTest, InvalidPrecomputedPlanCanFailStrictly) {
  const std::filesystem::path bad_path =
      std::filesystem::temp_directory_path() /
      "letbe_bad_required_precomputed_plan_strict.txt";
  {
    std::ofstream output(bad_path);
    output << "1 PURPLE 0 0 0\n";
  }

  LegacyStrategySolver solver;
  std::string error;
  ASSERT_TRUE(solver.LoadTemplate(TemplatePath(), &error)) << error;

  StrategyConfig config = PrecomputedConfig();
  config.required_precomputed_plan_path = bad_path.string();
  config.required_fallback_to_support_first = false;

  std::vector<PlacementStep> placements;
  EXPECT_FALSE(solver.Solve(FixedRequiredCounts(), config, &placements, &error));
  EXPECT_NE(error.find("precomputed"), std::string::npos) << error;
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
