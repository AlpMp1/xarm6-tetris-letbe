#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace letbe {
namespace runtime_config_writer {

enum class ValueType {
  kBool,
  kInt,
  kDouble,
  kString,
  kDoubleArray,
  kStringArray,
};

struct ConfigValue {
  ValueType type = ValueType::kString;
  bool bool_value = false;
  int int_value = 0;
  double double_value = 0.0;
  std::string string_value;
  std::vector<double> double_array;
  std::vector<std::string> string_array;
};

struct ConfigPatch {
  std::string path;
  ConfigValue value;
};

struct ConfigWriteResult {
  std::filesystem::path backup_path;
};

bool WriteRuntimeConfig(const std::filesystem::path& config_path,
                        const std::vector<ConfigPatch>& patches,
                        const std::string& backup_suffix,
                        ConfigWriteResult* result,
                        std::string* error);

std::optional<ValueType> ValueTypeForPath(const std::string& path);

}  // namespace runtime_config_writer
}  // namespace letbe
