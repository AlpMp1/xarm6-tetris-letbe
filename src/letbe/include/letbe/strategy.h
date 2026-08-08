#pragma once

#include <array>
#include <string>
#include <vector>

#include "letbe/types.h"

namespace letbe {

struct StrategyConfig;

// LegacyStrategySolver is intentionally named "Legacy" because this module is not trying
// to invent a new planner. Its job in the first Go version is much narrower:
// - load the original t.txt template
// - preserve the old 35-detected / 34-placed semantics
// - stop relying on freopen/stdin/global state
//
// In other words, we are refactoring the delivery mechanism around the strategy,
// not rewriting the strategy rule itself.
class LegacyStrategySolver {
 public:
  bool LoadTemplate(const std::string& path, std::string* error);
  bool Solve(const std::array<int, 7>& counts,
             const StrategyConfig& strategy_config,
             std::vector<PlacementStep>* placements,
             std::string* error) const;
  bool SolveAdvanced(const std::array<int, 7>& counts,
                     const std::vector<PieceColor>& color_order,
                     const StrategyConfig& strategy_config,
                     std::vector<PlacementStep>* placements,
                     std::string* error) const;
  bool ValidateSupportSequence(const std::vector<PlacementStep>& placements,
                               std::string* error) const;

 private:
  // Each cell offset describes one of the 4 unit squares that make up a tetromino
  // orientation, measured relative to the DFS anchor point.
  struct CellOffset {
    int dx = 0;
    int dy = 0;
  };

  // Orientation keeps the 4 occupied cells and the suction anchor index.
  // The suction anchor is important because the old planner does not only decide
  // where a piece is placed; it also decides which cell of that piece is treated
  // as the "board coordinate" stored in order.push_back(...).
  struct Orientation {
    std::array<CellOffset, 4> cells;
    int suck_index = 0;
  };

  struct PieceTemplate {
    std::vector<Orientation> orientations;
  };

  bool loaded_ = false;
  std::string template_path_;
  std::array<PieceTemplate, 7> pieces_;
  std::array<std::array<int, 10>, 14> board_seed_{};
  int initial_order_index_ = 0;
};

}  // namespace letbe
