#include "letbe/calibration_config_writer.h"

#include <cctype>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace letbe {
namespace calibration {
namespace {

std::string TrimAscii(const std::string& text) {
  std::size_t first = 0;
  while (first < text.size() &&
         std::isspace(static_cast<unsigned char>(text[first])) != 0) {
    ++first;
  }
  std::size_t last = text.size();
  while (last > first &&
         std::isspace(static_cast<unsigned char>(text[last - 1])) != 0) {
    --last;
  }
  return text.substr(first, last - first);
}

std::size_t IndentWidth(const std::string& line) {
  std::size_t count = 0;
  while (count < line.size() && line[count] == ' ') {
    ++count;
  }
  return count;
}

bool IsSupportedTransform(const std::string& transform_name) {
  return transform_name == "pick_transform" || transform_name == "place_transform";
}

std::size_t ExpectedCoefficientCount(PlanarModel model) {
  return model == PlanarModel::kHomography ? 9u : 6u;
}

bool ReadLines(const std::filesystem::path& path,
               std::vector<std::string>* lines,
               std::string* error) {
  if (lines == nullptr) {
    return false;
  }
  std::ifstream input(path);
  if (!input.is_open()) {
    if (error != nullptr) {
      *error = "failed to open config: " + path.string();
    }
    return false;
  }
  lines->clear();
  std::string line;
  while (std::getline(input, line)) {
    lines->push_back(line);
  }
  return true;
}

bool WriteLinesAtomic(const std::filesystem::path& path,
                      const std::vector<std::string>& lines,
                      std::string* error) {
  const std::filesystem::path tmp_path = path.string() + ".tmp";
  {
    std::ofstream output(tmp_path);
    if (!output.is_open()) {
      if (error != nullptr) {
        *error = "failed to open temp config: " + tmp_path.string();
      }
      return false;
    }
    for (const std::string& line : lines) {
      output << line << "\n";
    }
    output.flush();
    if (!output.good()) {
      if (error != nullptr) {
        *error = "failed while writing temp config: " + tmp_path.string();
      }
      return false;
    }
  }

  std::error_code ec;
  std::filesystem::rename(tmp_path, path, ec);
  if (ec) {
    if (error != nullptr) {
      *error = "failed to replace config: " + ec.message();
    }
    return false;
  }
  return true;
}

bool FindTransformBlock(const std::vector<std::string>& lines,
                        const std::string& transform_name,
                        std::size_t* begin,
                        std::size_t* end,
                        std::string* error) {
  if (begin == nullptr || end == nullptr) {
    return false;
  }

  bool in_calibration = false;
  for (std::size_t i = 0; i < lines.size(); ++i) {
    const std::string trimmed = TrimAscii(lines[i]);
    const std::size_t indent = IndentWidth(lines[i]);
    if (!in_calibration) {
      if (indent == 0 && trimmed == "calibration:") {
        in_calibration = true;
      }
      continue;
    }

    if (indent == 0 && !trimmed.empty()) {
      break;
    }
    if (indent == 2 && trimmed == transform_name + ":") {
      *begin = i;
      std::size_t block_end = lines.size();
      for (std::size_t j = i + 1; j < lines.size(); ++j) {
        const std::string next_trimmed = TrimAscii(lines[j]);
        if (next_trimmed.empty()) {
          block_end = j;
          break;
        }
        const std::size_t next_indent = IndentWidth(lines[j]);
        if (next_indent <= 2) {
          block_end = j;
          break;
        }
      }
      *end = block_end;
      return true;
    }
  }

  if (error != nullptr) {
    *error = "transform block not found: " + transform_name;
  }
  return false;
}

std::vector<std::string> SplitLines(const std::string& text) {
  std::vector<std::string> lines;
  std::stringstream stream(text);
  std::string line;
  while (std::getline(stream, line)) {
    lines.push_back(line);
  }
  return lines;
}

std::filesystem::path BackupPath(const std::filesystem::path& config_path,
                                 const std::string& backup_suffix) {
  std::string suffix = backup_suffix.empty() ? "backup" : backup_suffix;
  return config_path.string() + ".bak." + suffix;
}

}  // namespace

std::string BuildTransformYamlBlock(const std::string& transform_name,
                                    PlanarModel model,
                                    const std::vector<double>& coefficients) {
  std::ostringstream output;
  output << "  " << transform_name << ":\n";
  output << "    type: \"" << PlanarModelName(model) << "\"\n";
  output << "    coefficients:\n";
  output << "      [";
  output << std::fixed << std::setprecision(15);
  for (std::size_t i = 0; i < coefficients.size(); ++i) {
    if (i > 0) {
      output << ", ";
    }
    output << coefficients[i];
  }
  output << "]\n";
  return output.str();
}

bool WriteTransformToConfig(const std::filesystem::path& config_path,
                            const std::string& transform_name,
                            PlanarModel model,
                            const std::vector<double>& coefficients,
                            const std::string& backup_suffix,
                            TransformWriteResult* result,
                            std::string* error) {
  if (!IsSupportedTransform(transform_name)) {
    if (error != nullptr) {
      *error = "unsupported transform: " + transform_name;
    }
    return false;
  }
  const std::size_t expected_count = ExpectedCoefficientCount(model);
  if (coefficients.size() != expected_count) {
    if (error != nullptr) {
      std::ostringstream message;
      message << transform_name << " " << PlanarModelName(model) << " needs "
              << expected_count << " coefficients";
      *error = message.str();
    }
    return false;
  }

  std::vector<std::string> lines;
  if (!ReadLines(config_path, &lines, error)) {
    return false;
  }

  std::size_t begin = 0;
  std::size_t end = 0;
  if (!FindTransformBlock(lines, transform_name, &begin, &end, error)) {
    return false;
  }

  const std::filesystem::path backup_path = BackupPath(config_path, backup_suffix);
  std::error_code ec;
  std::filesystem::copy_file(config_path, backup_path,
                             std::filesystem::copy_options::overwrite_existing, ec);
  if (ec) {
    if (error != nullptr) {
      *error = "failed to back up config: " + ec.message();
    }
    return false;
  }

  const std::vector<std::string> replacement =
      SplitLines(BuildTransformYamlBlock(transform_name, model, coefficients));
  std::vector<std::string> updated;
  updated.reserve(lines.size() - (end - begin) + replacement.size());
  updated.insert(updated.end(), lines.begin(), lines.begin() + static_cast<long>(begin));
  updated.insert(updated.end(), replacement.begin(), replacement.end());
  updated.insert(updated.end(), lines.begin() + static_cast<long>(end), lines.end());

  if (!WriteLinesAtomic(config_path, updated, error)) {
    return false;
  }

  if (result != nullptr) {
    result->backup_path = backup_path;
  }
  return true;
}

}  // namespace calibration
}  // namespace letbe
