#include "letbe/strategy.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <fstream>
#include <functional>
#include <limits>
#include <sstream>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "letbe/runtime_config.h"

namespace letbe {
namespace {

constexpr int kBoardRows = 14;
constexpr int kBoardCols = 10;
constexpr int kEmptyCell = -1;
using Board = std::array<std::array<int, kBoardCols>, kBoardRows>;

std::string Trim(const std::string& input) {
  const auto first = input.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = input.find_last_not_of(" \t\r\n");
  return input.substr(first, last - first + 1);
}

bool NextNonEmptyLine(std::istream& input, std::string* line) {
  if (line == nullptr) {
    return false;
  }
  while (std::getline(input, *line)) {
    *line = Trim(*line);
    if (!line->empty()) {
      return true;
    }
  }
  return false;
}

bool StableReferenceEnabledForColor(const StrategyConfig& config,
                                    PieceColor color) {
  if (config.reference_point_mode != ReferencePointMode::kStable) {
    return false;
  }
  switch (color) {
    case PieceColor::ORANGE:
      return config.stable_orange_enabled;
    case PieceColor::RED:
      return config.stable_red_enabled;
    case PieceColor::YELLOW:
      return config.stable_yellow_enabled;
    case PieceColor::PURPLE:
      return config.stable_purple_enabled;
    case PieceColor::GREEN:
      return config.stable_green_enabled;
    case PieceColor::BLUE:
      return config.stable_blue_enabled;
    case PieceColor::BROWN:
      return config.stable_brown_enabled;
    default:
      return false;
  }
}

Board EmptyBoard() {
  Board board{};
  for (auto& row : board) {
    row.fill(kEmptyCell);
  }
  return board;
}

bool InBounds(int x, int y) {
  return x >= 0 && x < kBoardRows && y >= 0 && y < kBoardCols;
}

bool ParsePieceColorName(std::string name, PieceColor* color) {
  if (color == nullptr) {
    return false;
  }
  for (char& c : name) {
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  }
  for (PieceColor candidate : ManagedPieceColors()) {
    if (name == PieceColorToString(candidate)) {
      *color = candidate;
      return true;
    }
  }
  *color = PieceColor::UNKNOWN;
  return false;
}

struct PrecomputedPlanEntry {
  int step = 0;
  PieceColor color = PieceColor::UNKNOWN;
  int way = 0;
  int anchor_x = 0;
  int anchor_y = 0;
};

std::string DefaultRequiredPlanPath(const std::string& template_path) {
  const std::string filename = "required_color_diversity_optimal_plan.txt";
  const std::string::size_type slash = template_path.find_last_of("/\\");
  if (slash == std::string::npos) {
    return filename;
  }
  return template_path.substr(0, slash + 1) + filename;
}

bool ReadPrecomputedPlanFile(const std::string& path,
                             int expected_steps,
                             std::vector<PrecomputedPlanEntry>* entries,
                             std::string* error) {
  if (entries == nullptr) {
    if (error != nullptr) {
      *error = "precomputed plan entries pointer is null";
    }
    return false;
  }
  entries->clear();
  std::ifstream input(path);
  if (!input.is_open()) {
    if (error != nullptr) {
      *error = "cannot open precomputed required plan: " + path;
    }
    return false;
  }

  std::string line;
  int line_number = 0;
  while (std::getline(input, line)) {
    ++line_number;
    const std::string::size_type comment = line.find('#');
    if (comment != std::string::npos) {
      line = line.substr(0, comment);
    }
    line = Trim(line);
    if (line.empty()) {
      continue;
    }

    std::istringstream iss(line);
    PrecomputedPlanEntry entry;
    std::string color_name;
    if (!(iss >> entry.step >> color_name >> entry.way >> entry.anchor_x >>
          entry.anchor_y)) {
      if (error != nullptr) {
        std::ostringstream oss;
        oss << "invalid precomputed plan line " << line_number << ": " << line;
        *error = oss.str();
      }
      return false;
    }
    std::string trailing;
    if (iss >> trailing) {
      if (error != nullptr) {
        std::ostringstream oss;
        oss << "unexpected token in precomputed plan line " << line_number
            << ": " << trailing;
        *error = oss.str();
      }
      return false;
    }
    if (!ParsePieceColorName(color_name, &entry.color)) {
      if (error != nullptr) {
        std::ostringstream oss;
        oss << "invalid color in precomputed plan line " << line_number
            << ": " << color_name;
        *error = oss.str();
      }
      return false;
    }
    const int expected_step = static_cast<int>(entries->size()) + 1;
    if (entry.step != expected_step) {
      if (error != nullptr) {
        std::ostringstream oss;
        oss << "precomputed plan step must be contiguous, expected "
            << expected_step << " got " << entry.step;
        *error = oss.str();
      }
      return false;
    }
    entries->push_back(entry);
  }

  if (expected_steps > 0 &&
      static_cast<int>(entries->size()) != expected_steps) {
    if (error != nullptr) {
      std::ostringstream oss;
      oss << "precomputed plan has " << entries->size()
          << " steps, expected " << expected_steps;
      *error = oss.str();
    }
    return false;
  }
  return true;
}

bool HasFixedRequiredCounts(const std::array<int, 7>& counts) {
  for (int count : counts) {
    if (count != 5) {
      return false;
    }
  }
  return true;
}

}  // namespace

bool LegacyStrategySolver::LoadTemplate(const std::string& path, std::string* error) {
  std::ifstream input(path);
  if (!input.is_open()) {
    if (error != nullptr) {
      *error = "cannot open strategy template: " + path;
    }
    return false;
  }

  pieces_ = {};
  board_seed_ = {};
  initial_order_index_ = 0;

  std::string line;
  for (size_t piece_index = 0; piece_index < pieces_.size(); ++piece_index) {
    if (!NextNonEmptyLine(input, &line)) {
      if (error != nullptr) {
        *error = "strategy template ended early while reading piece definitions";
      }
      return false;
    }
    if (line.rfind("====", 0) != 0) {
      if (error != nullptr) {
        *error = "invalid strategy template header: " + line;
      }
      return false;
    }
    const int orientation_count = std::stoi(line.substr(4));
    pieces_[piece_index].orientations.clear();
    pieces_[piece_index].orientations.reserve(orientation_count);

    for (int orientation_index = 0; orientation_index < orientation_count; ++orientation_index) {
      Orientation orientation;
      bool found_suck = false;
      for (int cell_index = 0; cell_index < 4; ++cell_index) {
        if (!NextNonEmptyLine(input, &line)) {
          if (error != nullptr) {
            *error = "strategy template ended early while reading piece cells";
          }
          return false;
        }
        std::istringstream iss(line);
        int dx = 0;
        int dy = 0;
        int suck = 0;
        if (!(iss >> dx >> dy >> suck)) {
          if (error != nullptr) {
            *error = "failed to parse piece cell line: " + line;
          }
          return false;
        }
        orientation.cells[static_cast<size_t>(cell_index)] = {dx, dy};
        if (suck == 1) {
          orientation.suck_index = cell_index;
          found_suck = true;
        }
      }
      if (!found_suck) {
        if (error != nullptr) {
          *error = "strategy template orientation missing suction anchor";
        }
        return false;
      }
      pieces_[piece_index].orientations.push_back(orientation);
    }
  }

  for (size_t row = 0; row < board_seed_.size(); ++row) {
    if (!NextNonEmptyLine(input, &line)) {
      if (error != nullptr) {
        *error = "strategy template missing board seed";
      }
      return false;
    }
    std::istringstream iss(line);
    for (size_t col = 0; col < board_seed_[row].size(); ++col) {
      int value = 0;
      if (!(iss >> value)) {
        if (error != nullptr) {
          *error = "failed to parse board seed row: " + line;
        }
        return false;
      }
      if (value == 1) {
        initial_order_index_ = 1;
      }
      board_seed_[row][col] = value - 1;
    }
  }

  loaded_ = true;
  template_path_ = path;
  return true;
}

bool LegacyStrategySolver::Solve(const std::array<int, 7>& counts,
                                 const StrategyConfig& strategy_config,
                                 std::vector<PlacementStep>* placements,
                                 std::string* error) const {
  if (placements == nullptr) {
    if (error != nullptr) {
      *error = "placements pointer is null";
    }
    return false;
  }
  if (!loaded_) {
    if (error != nullptr) {
      *error = "strategy template is not loaded";
    }
    return false;
  }

  auto board = board_seed_;
  auto remaining = counts;
  placements->clear();
  bool found = false;
  int next_order_index = initial_order_index_;

  const auto can_place = [&](int id, int way, int x, int y) -> bool {
    for (const CellOffset& cell : pieces_[static_cast<size_t>(id)].orientations[static_cast<size_t>(way)].cells) {
      const int nx = x + cell.dx;
      const int ny = y + cell.dy;
      if (nx < 0 || nx >= static_cast<int>(board.size()) || ny < 0 ||
          ny >= static_cast<int>(board[0].size()) || board[static_cast<size_t>(nx)][static_cast<size_t>(ny)] != -1) {
        return false;
      }
    }
    return true;
  };

  const auto paint = [&](int id, int way, int x, int y, int value) {
    for (const CellOffset& cell : pieces_[static_cast<size_t>(id)].orientations[static_cast<size_t>(way)].cells) {
      board[static_cast<size_t>(x + cell.dx)][static_cast<size_t>(y + cell.dy)] = value;
    }
  };

  const auto average_reference = [](const Orientation& orientation) {
    double sum_x = 0.0;
    double sum_y = 0.0;
    for (const CellOffset& cell : orientation.cells) {
      sum_x += cell.dx;
      sum_y += cell.dy;
    }
    return std::pair<double, double>{sum_x / 4.0, sum_y / 4.0};
  };

  const auto long_edge_middle_reference =
      [](const Orientation& orientation, CellOffset* reference) {
        if (reference == nullptr) {
          return false;
        }
        for (const CellOffset& candidate : orientation.cells) {
          int same_x = 0;
          int min_y = candidate.dy;
          int max_y = candidate.dy;
          for (const CellOffset& cell : orientation.cells) {
            if (cell.dx == candidate.dx) {
              ++same_x;
              min_y = std::min(min_y, cell.dy);
              max_y = std::max(max_y, cell.dy);
            }
          }
          if (same_x == 3) {
            *reference = CellOffset{candidate.dx, (min_y + max_y) / 2};
            return true;
          }

          int same_y = 0;
          int min_x = candidate.dx;
          int max_x = candidate.dx;
          for (const CellOffset& cell : orientation.cells) {
            if (cell.dy == candidate.dy) {
              ++same_y;
              min_x = std::min(min_x, cell.dx);
              max_x = std::max(max_x, cell.dx);
            }
          }
          if (same_y == 3) {
            *reference = CellOffset{(min_x + max_x) / 2, candidate.dy};
            return true;
          }
        }
        return false;
      };

  const auto choose_reference =
      [&](PieceColor color, const Orientation& orientation,
          double* ref_x, double* ref_y, bool* stable_selected) {
        const CellOffset& suck =
            orientation.cells[static_cast<size_t>(orientation.suck_index)];
        *ref_x = suck.dx;
        *ref_y = suck.dy;
        *stable_selected = false;
        if (!StableReferenceEnabledForColor(strategy_config, color)) {
          return;
        }
        if (color == PieceColor::ORANGE || color == PieceColor::RED ||
            color == PieceColor::GREEN || color == PieceColor::BLUE ||
            color == PieceColor::BROWN) {
          const auto average = average_reference(orientation);
          *ref_x = average.first;
          *ref_y = average.second;
          *stable_selected = true;
          return;
        }
        if (color == PieceColor::YELLOW || color == PieceColor::PURPLE) {
          CellOffset middle;
          if (long_edge_middle_reference(orientation, &middle)) {
            *ref_x = middle.dx;
            *ref_y = middle.dy;
            *stable_selected = true;
          }
        }
      };

  const auto build_placement_from_plan =
      [&](PieceColor color, int way, int x, int y, int order_index,
          PlacementStep* placement, std::string* local_error) -> bool {
        if (placement == nullptr) {
          if (local_error != nullptr) {
            *local_error = "precomputed placement output is null";
          }
          return false;
        }
        const int id = PieceColorToIndex(color);
        if (id < 0 || id >= static_cast<int>(pieces_.size())) {
          if (local_error != nullptr) {
            *local_error = "precomputed plan has invalid color";
          }
          return false;
        }
        const auto& piece = pieces_[static_cast<size_t>(id)];
        if (way < 0 || way >= static_cast<int>(piece.orientations.size())) {
          if (local_error != nullptr) {
            std::ostringstream oss;
            oss << "precomputed plan has invalid orientation for "
                << PieceColorToString(color) << ": " << way;
            *local_error = oss.str();
          }
          return false;
        }

        const Orientation& orientation =
            piece.orientations[static_cast<size_t>(way)];
        const CellOffset& suck =
            orientation.cells[static_cast<size_t>(orientation.suck_index)];
        const auto center_reference = average_reference(orientation);
        double reference_x = 0.0;
        double reference_y = 0.0;
        bool stable_selected = false;
        choose_reference(color, orientation, &reference_x, &reference_y,
                         &stable_selected);

        placement->anchor_x = x;
        placement->anchor_y = y;
        placement->board_x = x + reference_x;
        placement->board_y = y + reference_y;
        placement->legacy_board_x = x + suck.dx;
        placement->legacy_board_y = y + suck.dy;
        placement->center_board_x = x + center_reference.first;
        placement->center_board_y = y + center_reference.second;
        placement->stable_place_reference_selected = stable_selected;
        placement->color = color;
        placement->way = way;
        placement->order_index = order_index;
        return true;
      };

  const auto solve_precomputed = [&]() -> bool {
    if (!HasFixedRequiredCounts(counts)) {
      if (error != nullptr) {
        *error = "precomputed required strategy requires fixed 5-per-color "
                 "counts";
      }
      return false;
    }
    const std::string plan_path =
        strategy_config.required_precomputed_plan_path.empty()
            ? DefaultRequiredPlanPath(template_path_)
            : strategy_config.required_precomputed_plan_path;
    std::vector<PrecomputedPlanEntry> entries;
    std::string local_error;
    if (!ReadPrecomputedPlanFile(plan_path, strategy_config.expected_commands,
                                 &entries, &local_error)) {
      if (error != nullptr) {
        *error = local_error;
      }
      return false;
    }

    std::array<int, 7> used{};
    std::vector<PlacementStep> precomputed;
    precomputed.reserve(entries.size());
    for (const PrecomputedPlanEntry& entry : entries) {
      const int id = PieceColorToIndex(entry.color);
      if (id < 0 || id >= static_cast<int>(used.size())) {
        if (error != nullptr) {
          *error = "precomputed plan has invalid color index";
        }
        return false;
      }
      ++used[static_cast<size_t>(id)];
      if (used[static_cast<size_t>(id)] > counts[static_cast<size_t>(id)]) {
        if (error != nullptr) {
          std::ostringstream oss;
          oss << "precomputed plan uses too many "
              << PieceColorToString(entry.color) << " pieces";
          *error = oss.str();
        }
        return false;
      }

      PlacementStep placement;
      if (!build_placement_from_plan(
              entry.color, entry.way, entry.anchor_x, entry.anchor_y,
              entry.step - 1, &placement, &local_error)) {
        if (error != nullptr) {
          *error = local_error;
        }
        return false;
      }
      precomputed.push_back(placement);
    }

    if (strategy_config.required_verify_precomputed_plan &&
        !ValidateSupportSequence(precomputed, &local_error)) {
      if (error != nullptr) {
        *error = "precomputed required plan failed validation: " +
                 local_error;
      }
      return false;
    }

    *placements = std::move(precomputed);
    return true;
  };

  if (strategy_config.required_mode == "precomputed_color_diversity") {
    std::string precomputed_error;
    std::string* previous_error = error;
    if (previous_error != nullptr) {
      precomputed_error = *previous_error;
      *previous_error = "";
    }
    if (solve_precomputed()) {
      return true;
    }
    if (previous_error != nullptr) {
      precomputed_error = *previous_error;
    }
    placements->clear();
    if (!strategy_config.required_fallback_to_support_first) {
      if (previous_error != nullptr) {
        *previous_error = "precomputed required strategy failed: " +
                          precomputed_error;
      }
      return false;
    }
    if (previous_error != nullptr) {
      *previous_error = "";
    }
  } else if (strategy_config.required_mode != "support_first") {
    if (error != nullptr) {
      *error = "unknown required strategy mode: " +
               strategy_config.required_mode;
    }
    return false;
  }

  std::function<void(int, int)> dfs;
  dfs = [&](int x, int y) {
    if (found) {
      return;
    }
    if (x >= static_cast<int>(board.size())) {
      return;
    }
    if (y == static_cast<int>(board[0].size())) {
      dfs(x + 1, 0);
      return;
    }
    if (board[static_cast<size_t>(x)][static_cast<size_t>(y)] != -1) {
      dfs(x, y + 1);
      return;
    }
    if (x == 13) {
      // Keep the legacy termination semantics: stop at the first empty cell in the
      // last row, which is why the planner only places 34 pieces.
      found = true;
      return;
    }

    for (int id = 0; id < 7; ++id) {
      if (remaining[static_cast<size_t>(id)] <= 0) {
        continue;
      }
      const auto& piece = pieces_[static_cast<size_t>(id)];
      for (int way = 0; way < static_cast<int>(piece.orientations.size()); ++way) {
        if (!can_place(id, way, x, y)) {
          continue;
        }
        remaining[static_cast<size_t>(id)]--;
        paint(id, way, x, y, next_order_index++);

        PieceColor color = PieceColor::UNKNOWN;
        PieceColorFromIndex(id, &color);
        const Orientation& orientation = piece.orientations[static_cast<size_t>(way)];
        const CellOffset& suck = orientation.cells[static_cast<size_t>(orientation.suck_index)];
        const auto center_reference = average_reference(orientation);
        double reference_x = 0.0;
        double reference_y = 0.0;
        bool stable_selected = false;
        choose_reference(color, orientation, &reference_x, &reference_y,
                         &stable_selected);

        PlacementStep placement;
        placement.anchor_x = x;
        placement.anchor_y = y;
        placement.board_x = x + reference_x;
        placement.board_y = y + reference_y;
        placement.legacy_board_x = x + suck.dx;
        placement.legacy_board_y = y + suck.dy;
        placement.center_board_x = x + center_reference.first;
        placement.center_board_y = y + center_reference.second;
        placement.stable_place_reference_selected = stable_selected;
        placement.color = color;
        placement.way = way;
        placement.order_index = next_order_index - 1;
        placements->push_back(placement);

        if (y == static_cast<int>(board[0].size()) - 1) {
          dfs(x + 1, 0);
        } else {
          dfs(x, y + 1);
        }
        if (found) {
          return;
        }

        placements->pop_back();
        paint(id, way, x, y, -1);
        remaining[static_cast<size_t>(id)]++;
        --next_order_index;
      }
    }
  };

  dfs(0, 0);
  if (!found) {
    placements->clear();
    if (error != nullptr) {
      *error = "legacy strategy failed to produce a 34-step plan";
    }
    return false;
  }
  return true;
}

bool LegacyStrategySolver::ValidateSupportSequence(
    const std::vector<PlacementStep>& placements,
    std::string* error) const {
  if (!loaded_) {
    if (error != nullptr) {
      *error = "strategy template is not loaded";
    }
    return false;
  }

  Board board = board_seed_;
  const auto check_step =
      [&](const PlacementStep& placement, size_t step_index) -> bool {
    const int id = PieceColorToIndex(placement.color);
    if (id < 0 || id >= static_cast<int>(pieces_.size())) {
      if (error != nullptr) {
        *error = "support validation failed: invalid color at step " +
                 std::to_string(step_index);
      }
      return false;
    }
    const auto& piece = pieces_[static_cast<size_t>(id)];
    if (placement.way < 0 ||
        placement.way >= static_cast<int>(piece.orientations.size())) {
      if (error != nullptr) {
        *error = "support validation failed: invalid orientation at step " +
                 std::to_string(step_index);
      }
      return false;
    }

    const Orientation& orientation =
        piece.orientations[static_cast<size_t>(placement.way)];
    bool touches_first_layer = false;
    bool supported_by_previous = false;
    for (const CellOffset& cell : orientation.cells) {
      const int x = placement.anchor_x + cell.dx;
      const int y = placement.anchor_y + cell.dy;
      if (!InBounds(x, y)) {
        if (error != nullptr) {
          std::ostringstream oss;
          oss << "support validation failed: step=" << step_index
              << " color=" << PieceColorToString(placement.color)
              << " cell=(" << x << "," << y << ") is out of board";
          *error = oss.str();
        }
        return false;
      }
      if (board[static_cast<size_t>(x)][static_cast<size_t>(y)] != kEmptyCell) {
        if (error != nullptr) {
          std::ostringstream oss;
          oss << "support validation failed: step=" << step_index
              << " color=" << PieceColorToString(placement.color)
              << " cell=(" << x << "," << y << ") overlaps an occupied cell";
          *error = oss.str();
        }
        return false;
      }
      if (x == 0) {
        touches_first_layer = true;
      } else if (board[static_cast<size_t>(x - 1)][static_cast<size_t>(y)] !=
                 kEmptyCell) {
        supported_by_previous = true;
      }
    }

    if (!touches_first_layer && !supported_by_previous) {
      if (error != nullptr) {
        std::ostringstream oss;
        oss << "support validation failed: step=" << step_index
            << " color=" << PieceColorToString(placement.color)
            << " has no overlap support on the previous layer";
        *error = oss.str();
      }
      return false;
    }

    for (const CellOffset& cell : orientation.cells) {
      const int x = placement.anchor_x + cell.dx;
      const int y = placement.anchor_y + cell.dy;
      board[static_cast<size_t>(x)][static_cast<size_t>(y)] =
          static_cast<int>(step_index);
    }
    return true;
  };

  for (size_t i = 0; i < placements.size(); ++i) {
    if (!check_step(placements[i], i)) {
      return false;
    }
  }
  return true;
}

bool LegacyStrategySolver::SolveAdvanced(
    const std::array<int, 7>& counts,
    const std::vector<PieceColor>& color_order,
    const StrategyConfig& strategy_config,
    std::vector<PlacementStep>* placements,
    std::string* error) const {
  if (placements == nullptr) {
    if (error != nullptr) {
      *error = "placements pointer is null";
    }
    return false;
  }
  if (!loaded_) {
    if (error != nullptr) {
      *error = "strategy template is not loaded";
    }
    return false;
  }
  placements->clear();

  std::array<int, 7> remaining = counts;
  std::vector<int> piece_sequence;
  for (PieceColor color : color_order) {
    const int id = PieceColorToIndex(color);
    if (id < 0 || id >= 7) {
      continue;
    }
    while (remaining[static_cast<size_t>(id)] > 0) {
      piece_sequence.push_back(id);
      --remaining[static_cast<size_t>(id)];
    }
  }
  for (size_t id = 0; id < remaining.size(); ++id) {
    if (remaining[id] > 0) {
      PieceColor color = PieceColor::UNKNOWN;
      PieceColorFromIndex(static_cast<int>(id), &color);
      if (error != nullptr) {
        *error = "advanced color order is missing detected color: " +
                 PieceColorToString(color);
      }
      return false;
    }
  }
  if (piece_sequence.empty()) {
    return true;
  }

  const auto average_reference = [](const Orientation& orientation) {
    double sum_x = 0.0;
    double sum_y = 0.0;
    for (const CellOffset& cell : orientation.cells) {
      sum_x += cell.dx;
      sum_y += cell.dy;
    }
    return std::pair<double, double>{sum_x / 4.0, sum_y / 4.0};
  };

  const auto long_edge_middle_reference =
      [](const Orientation& orientation, CellOffset* reference) {
        if (reference == nullptr) {
          return false;
        }
        for (const CellOffset& candidate : orientation.cells) {
          int same_x = 0;
          int min_y = candidate.dy;
          int max_y = candidate.dy;
          for (const CellOffset& cell : orientation.cells) {
            if (cell.dx == candidate.dx) {
              ++same_x;
              min_y = std::min(min_y, cell.dy);
              max_y = std::max(max_y, cell.dy);
            }
          }
          if (same_x == 3) {
            *reference = CellOffset{candidate.dx, (min_y + max_y) / 2};
            return true;
          }

          int same_y = 0;
          int min_x = candidate.dx;
          int max_x = candidate.dx;
          for (const CellOffset& cell : orientation.cells) {
            if (cell.dy == candidate.dy) {
              ++same_y;
              min_x = std::min(min_x, cell.dx);
              max_x = std::max(max_x, cell.dx);
            }
          }
          if (same_y == 3) {
            *reference = CellOffset{(min_x + max_x) / 2, candidate.dy};
            return true;
          }
        }
        return false;
      };

  const auto choose_reference =
      [&](PieceColor color, const Orientation& orientation,
          double* ref_x, double* ref_y, bool* stable_selected) {
        const CellOffset& suck =
            orientation.cells[static_cast<size_t>(orientation.suck_index)];
        *ref_x = suck.dx;
        *ref_y = suck.dy;
        *stable_selected = false;
        if (!StableReferenceEnabledForColor(strategy_config, color)) {
          return;
        }
        if (color == PieceColor::ORANGE || color == PieceColor::RED ||
            color == PieceColor::GREEN || color == PieceColor::BLUE ||
            color == PieceColor::BROWN) {
          const auto average = average_reference(orientation);
          *ref_x = average.first;
          *ref_y = average.second;
          *stable_selected = true;
          return;
        }
        if (color == PieceColor::YELLOW || color == PieceColor::PURPLE) {
          CellOffset middle;
          if (long_edge_middle_reference(orientation, &middle)) {
            *ref_x = middle.dx;
            *ref_y = middle.dy;
            *stable_selected = true;
          }
        }
      };

  const auto can_place_supported =
      [&](const Board& board, int id, int way, int anchor_x, int anchor_y,
          int* support_count, int* max_x_out) -> bool {
        const Orientation& orientation =
            pieces_[static_cast<size_t>(id)].orientations[static_cast<size_t>(way)];
        bool touches_first_layer = false;
        bool supported_by_previous = false;
        int local_support_count = 0;
        int max_x = std::numeric_limits<int>::min();
        for (const CellOffset& cell : orientation.cells) {
          const int x = anchor_x + cell.dx;
          const int y = anchor_y + cell.dy;
          if (!InBounds(x, y) ||
              board[static_cast<size_t>(x)][static_cast<size_t>(y)] !=
                  kEmptyCell) {
            return false;
          }
          max_x = std::max(max_x, x);
          if (x == 0) {
            touches_first_layer = true;
            ++local_support_count;
          } else if (board[static_cast<size_t>(x - 1)][static_cast<size_t>(y)] !=
                     kEmptyCell) {
            supported_by_previous = true;
            ++local_support_count;
          }
        }
        if (!touches_first_layer && !supported_by_previous) {
          return false;
        }
        if (support_count != nullptr) {
          *support_count = local_support_count;
        }
        if (max_x_out != nullptr) {
          *max_x_out = max_x;
        }
        return true;
      };

  const auto paint = [&](Board* board, int id, int way, int anchor_x,
                         int anchor_y, int value) {
    const Orientation& orientation =
        pieces_[static_cast<size_t>(id)].orientations[static_cast<size_t>(way)];
    for (const CellOffset& cell : orientation.cells) {
      (*board)[static_cast<size_t>(anchor_x + cell.dx)]
              [static_cast<size_t>(anchor_y + cell.dy)] = value;
    }
  };

  struct Candidate {
    int way = 0;
    int anchor_x = 0;
    int anchor_y = 0;
    int support_count = 0;
    int max_x = 0;
    double center_y_distance = 0.0;
  };

  const auto make_placement =
      [&](int id, const Candidate& candidate, size_t index) {
        PieceColor color = PieceColor::UNKNOWN;
        PieceColorFromIndex(id, &color);
        const Orientation& orientation =
            pieces_[static_cast<size_t>(id)]
                .orientations[static_cast<size_t>(candidate.way)];
        const CellOffset& suck =
            orientation.cells[static_cast<size_t>(orientation.suck_index)];
        const auto center = average_reference(orientation);
        double reference_x = 0.0;
        double reference_y = 0.0;
        bool stable_selected = false;
        choose_reference(color, orientation, &reference_x, &reference_y,
                         &stable_selected);

        PlacementStep placement;
        placement.anchor_x = candidate.anchor_x;
        placement.anchor_y = candidate.anchor_y;
        placement.board_x = candidate.anchor_x + reference_x;
        placement.board_y = candidate.anchor_y + reference_y;
        placement.legacy_board_x = candidate.anchor_x + suck.dx;
        placement.legacy_board_y = candidate.anchor_y + suck.dy;
        placement.center_board_x = candidate.anchor_x + center.first;
        placement.center_board_y = candidate.anchor_y + center.second;
        placement.stable_place_reference_selected = stable_selected;
        placement.color = color;
        placement.way = candidate.way;
        placement.order_index = static_cast<int>(index);
        return placement;
      };

  const auto collect_candidates = [&](const Board& board, int id) {
    const auto& piece = pieces_[static_cast<size_t>(id)];
    std::vector<Candidate> candidates;
    for (int x = 0; x < kBoardRows; ++x) {
      for (int y = 0; y < kBoardCols; ++y) {
        for (int way = 0; way < static_cast<int>(piece.orientations.size());
             ++way) {
          int support_count = 0;
          int max_x = 0;
          if (!can_place_supported(board, id, way, x, y, &support_count,
                                   &max_x)) {
            continue;
          }
          const auto center =
              average_reference(piece.orientations[static_cast<size_t>(way)]);
          candidates.push_back(Candidate{
              way, x, y, support_count, max_x,
              std::abs((static_cast<double>(y) + center.second) -
                       (static_cast<double>(kBoardCols - 1) / 2.0))});
        }
      }
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const Candidate& lhs, const Candidate& rhs) {
                if (lhs.max_x != rhs.max_x) {
                  return lhs.max_x < rhs.max_x;
                }
                if (lhs.support_count != rhs.support_count) {
                  return lhs.support_count > rhs.support_count;
                }
                if (lhs.center_y_distance != rhs.center_y_distance) {
                  return lhs.center_y_distance < rhs.center_y_distance;
                }
                if (lhs.anchor_x != rhs.anchor_x) {
                  return lhs.anchor_x < rhs.anchor_x;
                }
                return lhs.anchor_y < rhs.anchor_y;
              });
    return candidates;
  };

  const int max_nodes =
      strategy_config.advanced_max_search_nodes <= 0
          ? std::numeric_limits<int>::max()
          : strategy_config.advanced_max_search_nodes;
  const double max_time_sec = strategy_config.advanced_max_search_time_sec;

  const auto solve_support_first = [&]() -> bool {
    Board board = EmptyBoard();
    std::vector<PlacementStep> current;
    int nodes = 0;
    const auto search_start = std::chrono::steady_clock::now();
    const auto budget_exceeded = [&](int node_count) {
      if (node_count >= max_nodes) {
        return true;
      }
      if (max_time_sec <= 0.0) {
        return false;
      }
      const std::chrono::duration<double> elapsed =
          std::chrono::steady_clock::now() - search_start;
      return elapsed.count() >= max_time_sec;
    };

    std::function<bool(size_t)> dfs = [&](size_t index) -> bool {
      if (index == piece_sequence.size()) {
        return true;
      }
      if (budget_exceeded(++nodes)) {
        return false;
      }

      const int id = piece_sequence[index];
      const std::vector<Candidate> candidates = collect_candidates(board, id);
      for (const Candidate& candidate : candidates) {
        paint(&board, id, candidate.way, candidate.anchor_x,
              candidate.anchor_y, static_cast<int>(index));
        current.push_back(make_placement(id, candidate, index));
        if (dfs(index + 1)) {
          return true;
        }
        current.pop_back();
        paint(&board, id, candidate.way, candidate.anchor_x,
              candidate.anchor_y, kEmptyCell);
      }
      return false;
    };

    if (!dfs(0)) {
      if (error != nullptr) {
        std::ostringstream oss;
        oss << "advanced support_first strategy failed, nodes=" << nodes;
        *error = oss.str();
      }
      return false;
    }
    *placements = current;
    return true;
  };

  struct BoardQuality {
    int full_rows = 0;
    int prefix_full_rows = 0;
    int highest_occupied_row = -1;
    int lower_empty_weighted = 0;
    int support_sum = 0;
    double center_sum = 0.0;
    std::array<int, kBoardRows> row_counts{};
  };

  const auto evaluate_board = [&](const Board& board, int support_sum,
                                  double center_sum) {
    BoardQuality quality;
    quality.support_sum = support_sum;
    quality.center_sum = center_sum;
    quality.row_counts.fill(0);
    for (int x = 0; x < kBoardRows; ++x) {
      for (int y = 0; y < kBoardCols; ++y) {
        if (board[static_cast<size_t>(x)][static_cast<size_t>(y)] !=
            kEmptyCell) {
          ++quality.row_counts[static_cast<size_t>(x)];
        }
      }
      if (quality.row_counts[static_cast<size_t>(x)] == kBoardCols) {
        ++quality.full_rows;
      }
      if (quality.row_counts[static_cast<size_t>(x)] > 0) {
        quality.highest_occupied_row = x;
      }
    }
    for (int x = 0; x < kBoardRows; ++x) {
      if (quality.row_counts[static_cast<size_t>(x)] == kBoardCols) {
        ++quality.prefix_full_rows;
      } else {
        break;
      }
    }
    for (int x = 0; x <= quality.highest_occupied_row; ++x) {
      const int empty_in_row =
          kBoardCols - quality.row_counts[static_cast<size_t>(x)];
      quality.lower_empty_weighted += (kBoardRows - x) * empty_in_row;
    }
    return quality;
  };

  const auto better_quality = [](const BoardQuality& lhs,
                                 const BoardQuality& rhs) {
    if (lhs.full_rows != rhs.full_rows) {
      return lhs.full_rows > rhs.full_rows;
    }
    if (lhs.prefix_full_rows != rhs.prefix_full_rows) {
      return lhs.prefix_full_rows > rhs.prefix_full_rows;
    }
    for (int x = 0; x < kBoardRows; ++x) {
      if (lhs.row_counts[static_cast<size_t>(x)] !=
          rhs.row_counts[static_cast<size_t>(x)]) {
        return lhs.row_counts[static_cast<size_t>(x)] >
               rhs.row_counts[static_cast<size_t>(x)];
      }
    }
    if (lhs.lower_empty_weighted != rhs.lower_empty_weighted) {
      return lhs.lower_empty_weighted < rhs.lower_empty_weighted;
    }
    if (lhs.highest_occupied_row != rhs.highest_occupied_row) {
      return lhs.highest_occupied_row < rhs.highest_occupied_row;
    }
    if (lhs.support_sum != rhs.support_sum) {
      return lhs.support_sum > rhs.support_sum;
    }
    return lhs.center_sum < rhs.center_sum;
  };

  const auto board_key = [](const Board& board) {
    std::string key;
    key.reserve(kBoardRows * kBoardCols);
    for (int x = 0; x < kBoardRows; ++x) {
      for (int y = 0; y < kBoardCols; ++y) {
        key.push_back(board[static_cast<size_t>(x)][static_cast<size_t>(y)] ==
                              kEmptyCell
                          ? '0'
                          : '1');
      }
    }
    return key;
  };

  const auto solve_row_fullness = [&]() -> bool {
    struct SearchState {
      Board board = EmptyBoard();
      std::vector<PlacementStep> placements;
      BoardQuality quality;
      int support_sum = 0;
      double center_sum = 0.0;
    };

    int nodes = 0;
    const int beam_width = std::max(1, strategy_config.advanced_beam_width);
    const int max_expand = strategy_config.advanced_max_expand_per_state;
    const auto search_start = std::chrono::steady_clock::now();
    const auto budget_exceeded = [&](int node_count) {
      if (node_count >= max_nodes) {
        return true;
      }
      if (max_time_sec <= 0.0) {
        return false;
      }
      const std::chrono::duration<double> elapsed =
          std::chrono::steady_clock::now() - search_start;
      return elapsed.count() >= max_time_sec;
    };
    SearchState initial;
    initial.quality = evaluate_board(initial.board, 0, 0.0);
    std::vector<SearchState> beam{initial};

    for (size_t index = 0; index < piece_sequence.size(); ++index) {
      const int id = piece_sequence[index];
      std::vector<SearchState> next_states;
      for (const SearchState& state : beam) {
        if (budget_exceeded(nodes)) {
          break;
        }
        std::vector<Candidate> candidates = collect_candidates(state.board, id);
        if (max_expand > 0 &&
            static_cast<int>(candidates.size()) > max_expand) {
          candidates.resize(static_cast<size_t>(max_expand));
        }
        for (const Candidate& candidate : candidates) {
          if (budget_exceeded(++nodes)) {
            break;
          }
          SearchState next = state;
          paint(&next.board, id, candidate.way, candidate.anchor_x,
                candidate.anchor_y, static_cast<int>(index));
          next.placements.push_back(make_placement(id, candidate, index));
          next.support_sum += candidate.support_count;
          next.center_sum += candidate.center_y_distance;
          next.quality =
              evaluate_board(next.board, next.support_sum, next.center_sum);
          next_states.push_back(std::move(next));
        }
      }
      if (next_states.empty()) {
        if (error != nullptr) {
          std::ostringstream oss;
          oss << "advanced row_fullness strategy failed at depth=" << index
              << ", nodes=" << nodes;
          *error = oss.str();
        }
        return false;
      }
      std::sort(next_states.begin(), next_states.end(),
                [&](const SearchState& lhs, const SearchState& rhs) {
                  return better_quality(lhs.quality, rhs.quality);
                });
      std::vector<SearchState> pruned;
      pruned.reserve(static_cast<size_t>(beam_width));
      std::unordered_set<std::string> seen;
      for (SearchState& state : next_states) {
        if (!seen.insert(board_key(state.board)).second) {
          continue;
        }
        pruned.push_back(std::move(state));
        if (static_cast<int>(pruned.size()) >= beam_width) {
          break;
        }
      }
      beam = std::move(pruned);
    }

    if (beam.empty()) {
      if (error != nullptr) {
        *error = "advanced row_fullness strategy produced no complete state";
      }
      return false;
    }
    std::sort(beam.begin(), beam.end(),
              [&](const SearchState& lhs, const SearchState& rhs) {
                return better_quality(lhs.quality, rhs.quality);
              });
    *placements = beam.front().placements;
    return true;
  };

  bool solved = false;
  if (strategy_config.advanced_mode == "support_first") {
    solved = solve_support_first();
  } else if (strategy_config.advanced_mode == "row_fullness") {
    solved = solve_row_fullness();
    if (!solved && strategy_config.advanced_fallback_to_support_first) {
      std::string ignored_error;
      std::string* previous_error = error;
      if (previous_error != nullptr) {
        ignored_error = *previous_error;
      }
      placements->clear();
      solved = solve_support_first();
      if (!solved && previous_error != nullptr && !ignored_error.empty()) {
        *previous_error = ignored_error + "; fallback also failed: " +
                          *previous_error;
      }
    }
  } else {
    if (error != nullptr) {
      *error = "unknown advanced strategy mode: " +
               strategy_config.advanced_mode;
    }
    return false;
  }

  if (!solved) {
    return false;
  }
  return ValidateSupportSequence(*placements, error);
}

}  // namespace letbe
