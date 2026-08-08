#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include "letbe/calibration_fit.h"

namespace letbe {
namespace calibration {

struct TransformWriteResult {
  std::filesystem::path backup_path;
};

bool WriteTransformToConfig(const std::filesystem::path& config_path,
                            const std::string& transform_name,
                            PlanarModel model,
                            const std::vector<double>& coefficients,
                            const std::string& backup_suffix,
                            TransformWriteResult* result,
                            std::string* error);

std::string BuildTransformYamlBlock(const std::string& transform_name,
                                    PlanarModel model,
                                    const std::vector<double>& coefficients);

}  // namespace calibration
}  // namespace letbe
