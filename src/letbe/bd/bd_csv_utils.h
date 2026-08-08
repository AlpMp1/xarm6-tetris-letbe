#pragma once

#include <algorithm>
#include <cctype>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace letbe {
namespace bd {

// A single calibration CSV row.
//
// The first version intentionally keeps the same columns as the Re5 tools:
// label,pixel_x,pixel_y,robot_x,robot_y,robot_z,robot_roll,robot_pitch,robot_yaw
//
// For pick calibration:
// - pixel_x / pixel_y mean image pixel coordinates
//
// For place calibration:
// - pixel_x / pixel_y are reused to store board-local x/y coordinates
//
// Keeping the same schema for both pick/place makes the workflow simpler:
// one parser, one inspector, one fitter, one mental model.
struct CalibrationPairRow {
  std::string label;
  std::optional<double> pixel_x;
  std::optional<double> pixel_y;
  std::optional<double> robot_x;
  std::optional<double> robot_y;
  std::optional<double> robot_z;
  std::optional<double> robot_roll;
  std::optional<double> robot_pitch;
  std::optional<double> robot_yaw;
};

inline std::string TrimAsciiWhitespace(const std::string& text) {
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

inline std::string StripUtf8Bom(const std::string& text) {
  if (text.size() >= 3 &&
      static_cast<unsigned char>(text[0]) == 0xEF &&
      static_cast<unsigned char>(text[1]) == 0xBB &&
      static_cast<unsigned char>(text[2]) == 0xBF) {
    return text.substr(3);
  }
  return text;
}

inline bool EqualsIgnoreAsciiCase(const std::string& left, const std::string& right) {
  if (left.size() != right.size()) {
    return false;
  }
  for (std::size_t i = 0; i < left.size(); ++i) {
    if (std::tolower(static_cast<unsigned char>(left[i])) !=
        std::tolower(static_cast<unsigned char>(right[i]))) {
      return false;
    }
  }
  return true;
}

inline bool IsCommentOrEmptyCsvLine(const std::string& line) {
  const std::string trimmed = TrimAsciiWhitespace(StripUtf8Bom(line));
  if (trimmed.empty()) {
    return true;
  }
  if (trimmed[0] == '#' || trimmed[0] == ';') {
    return true;
  }
  return trimmed.size() >= 2 && trimmed[0] == '/' && trimmed[1] == '/';
}

inline std::vector<std::string> SplitCsvLine(const std::string& line) {
  std::vector<std::string> cells;
  std::stringstream stream(line);
  std::string cell;
  while (std::getline(stream, cell, ',')) {
    cells.push_back(TrimAsciiWhitespace(cell));
  }
  if (!cells.empty()) {
    cells[0] = StripUtf8Bom(cells[0]);
  }
  return cells;
}

inline bool LooksLikeCalibrationHeader(const std::vector<std::string>& cells) {
  static const char* kExpectedHeaders[] = {
      "label", "pixel_x", "pixel_y", "robot_x", "robot_y",
      "robot_z", "robot_roll", "robot_pitch", "robot_yaw"};

  if (cells.empty()) {
    return false;
  }

  int matched = 0;
  const std::size_t comparable_count =
      std::min(cells.size(), sizeof(kExpectedHeaders) / sizeof(kExpectedHeaders[0]));
  for (std::size_t i = 0; i < comparable_count; ++i) {
    if (EqualsIgnoreAsciiCase(cells[i], kExpectedHeaders[i])) {
      ++matched;
    }
  }
  return matched >= 2 || EqualsIgnoreAsciiCase(cells[0], "label");
}

inline std::optional<double> ParseOptionalDouble(const std::string& text) {
  if (text.empty()) {
    return std::nullopt;
  }
  try {
    return std::stod(text);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

inline std::vector<CalibrationPairRow> LoadCalibrationRows(
    const std::filesystem::path& csv_path) {
  std::vector<CalibrationPairRow> rows;
  if (!std::filesystem::exists(csv_path)) {
    return rows;
  }

  std::ifstream input(csv_path);
  std::string line;
  bool first_data_line = true;
  while (std::getline(input, line)) {
    if (IsCommentOrEmptyCsvLine(line)) {
      continue;
    }

    const std::vector<std::string> cells = SplitCsvLine(line);
    if (cells.empty()) {
      continue;
    }
    if (first_data_line && LooksLikeCalibrationHeader(cells)) {
      first_data_line = false;
      continue;
    }
    first_data_line = false;

    CalibrationPairRow row;
    if (!cells.empty()) {
      row.label = TrimAsciiWhitespace(cells[0]);
    }
    if (cells.size() > 1) row.pixel_x = ParseOptionalDouble(cells[1]);
    if (cells.size() > 2) row.pixel_y = ParseOptionalDouble(cells[2]);
    if (cells.size() > 3) row.robot_x = ParseOptionalDouble(cells[3]);
    if (cells.size() > 4) row.robot_y = ParseOptionalDouble(cells[4]);
    if (cells.size() > 5) row.robot_z = ParseOptionalDouble(cells[5]);
    if (cells.size() > 6) row.robot_roll = ParseOptionalDouble(cells[6]);
    if (cells.size() > 7) row.robot_pitch = ParseOptionalDouble(cells[7]);
    if (cells.size() > 8) row.robot_yaw = ParseOptionalDouble(cells[8]);
    rows.push_back(row);
  }
  return rows;
}

inline std::string FormatOptionalDouble(const std::optional<double>& value) {
  if (!value.has_value()) {
    return {};
  }
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(6) << *value;
  return stream.str();
}

inline bool SaveCalibrationRows(const std::filesystem::path& csv_path,
                                const std::vector<CalibrationPairRow>& rows) {
  const std::filesystem::path parent =
      csv_path.parent_path().empty() ? std::filesystem::current_path()
                                     : csv_path.parent_path();
  std::filesystem::create_directories(parent);

  std::ofstream output(csv_path);
  if (!output.is_open()) {
    return false;
  }
  output << "label,pixel_x,pixel_y,robot_x,robot_y,robot_z,robot_roll,robot_pitch,robot_yaw\n";
  for (const CalibrationPairRow& row : rows) {
    output << row.label << ","
           << FormatOptionalDouble(row.pixel_x) << ","
           << FormatOptionalDouble(row.pixel_y) << ","
           << FormatOptionalDouble(row.robot_x) << ","
           << FormatOptionalDouble(row.robot_y) << ","
           << FormatOptionalDouble(row.robot_z) << ","
           << FormatOptionalDouble(row.robot_roll) << ","
           << FormatOptionalDouble(row.robot_pitch) << ","
           << FormatOptionalDouble(row.robot_yaw) << "\n";
  }
  return true;
}

inline CalibrationPairRow* FindOrCreateCalibrationRow(std::vector<CalibrationPairRow>* rows,
                                                      const std::string& label) {
  if (rows == nullptr) {
    return nullptr;
  }

  const std::string normalized_label = TrimAsciiWhitespace(label);
  auto iter = std::find_if(rows->begin(), rows->end(), [&](const CalibrationPairRow& row) {
    return TrimAsciiWhitespace(row.label) == normalized_label;
  });
  if (iter != rows->end()) {
    iter->label = normalized_label;
    return &(*iter);
  }

  rows->push_back(CalibrationPairRow{});
  rows->back().label = normalized_label;
  return &rows->back();
}

}  // namespace bd
}  // namespace letbe
