#pragma once

#include <map>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "letbe/runtime_config.h"
#include "letbe/target.h"
#include "letbe/types.h"

namespace letbe {

struct ManualLabelmeResult {
  std::map<PieceColor, std::vector<Target>> targets_by_color;
  int total_targets = 0;
  std::vector<std::string> warnings;
};

bool LoadManualLabelmeTargets(const std::string& json_path,
                              const AppConfig& config,
                              ManualLabelmeResult* result,
                              std::string* error);

void DrawManualLabelmeTargets(const ManualLabelmeResult& result,
                              cv::Mat* annotated);

std::string ManualLabelmeCountsSummary(const ManualLabelmeResult& result);

// Per-color summary of the inferred orientation: status code, updown (U/D),
// and whether the polygon decoded into a valid shape (:BLOCKED otherwise).
std::string ManualLabelmeOrientationSummary(const ManualLabelmeResult& result);

// Read the top-level letbe_expected_total that the draft exporter wrote, so the
// load step can report the same expected count the gate judged against.  Returns
// fallback when the field is absent or invalid (older drafts, required drafts).
int ManualLabelmeExpectedTotal(const std::string& json_path, int fallback);

}  // namespace letbe
