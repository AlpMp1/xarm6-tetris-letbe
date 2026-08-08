#include "letbe/calibration_session.h"

#include "bd_csv_utils.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>

namespace letbe {
namespace calibration {
namespace {

std::string Trim(const std::string& text) {
  return letbe::bd::TrimAsciiWhitespace(text);
}

bool HasRobotPose(const letbe::bd::CalibrationPairRow& row) {
  return row.robot_x.has_value() && row.robot_y.has_value() &&
         row.robot_z.has_value() && row.robot_roll.has_value() &&
         row.robot_pitch.has_value() && row.robot_yaw.has_value();
}

std::string JsonEscape(const std::string& text) {
  std::ostringstream output;
  for (const char c : text) {
    switch (c) {
      case '\\':
        output << "\\\\";
        break;
      case '"':
        output << "\\\"";
        break;
      case '\n':
        output << "\\n";
        break;
      case '\r':
        output << "\\r";
        break;
      case '\t':
        output << "\\t";
        break;
      default:
        output << c;
        break;
    }
  }
  return output.str();
}

void AppendOperationLog(const SessionPaths& paths,
                        const std::string& action,
                        const std::string& label,
                        const std::string& detail) {
  std::ofstream output(paths.operation_log, std::ios::app);
  if (!output.is_open()) {
    return;
  }
  output << "{\"action\":\"" << JsonEscape(action) << "\",\"label\":\""
         << JsonEscape(label) << "\",\"detail\":\"" << JsonEscape(detail)
         << "\"}\n";
}

std::map<std::string, bool> LoadStatus(const std::filesystem::path& path) {
  std::map<std::string, bool> status;
  if (!std::filesystem::exists(path)) {
    return status;
  }
  std::ifstream input(path);
  std::string line;
  bool first = true;
  while (std::getline(input, line)) {
    if (first) {
      first = false;
      if (line.find("label") != std::string::npos) {
        continue;
      }
    }
    const std::vector<std::string> cells = letbe::bd::SplitCsvLine(line);
    if (cells.size() < 2 || cells[0].empty()) {
      continue;
    }
    status[Trim(cells[0])] = cells[1] == "1" || cells[1] == "true";
  }
  return status;
}

bool SaveStatus(const std::filesystem::path& path,
                const std::map<std::string, bool>& status,
                std::string* error) {
  std::filesystem::create_directories(path.parent_path());
  std::ofstream output(path);
  if (!output.is_open()) {
    if (error != nullptr) {
      *error = "failed to open row status csv: " + path.string();
    }
    return false;
  }
  output << "label,pose_needs_review\n";
  for (const auto& item : status) {
    output << item.first << "," << (item.second ? "1" : "0") << "\n";
  }
  return true;
}

SessionPaths MakePaths(const std::filesystem::path& bd_rect_root,
                       CalibrationArea area,
                       const std::string& timestamp) {
  SessionPaths paths;
  paths.area = area;
  paths.session_id = std::string(AreaPrefix(area)) + "_session_" + timestamp;
  paths.root = bd_rect_root / paths.session_id;
  paths.frames = paths.root / "frames";
  paths.pairs_csv = paths.root / (area == CalibrationArea::kPick ? "pick_pairs.csv"
                                                                 : "place_pairs.csv");
  paths.row_status_csv = paths.root / "row_status.csv";
  paths.extraction_report = paths.root / "extraction_report.json";
  paths.fit_report = paths.root / "fit_report.json";
  paths.operation_log = paths.root / "operation_log.jsonl";
  return paths;
}

std::vector<SessionRow> ToSessionRows(
    const std::vector<letbe::bd::CalibrationPairRow>& csv_rows,
    const std::map<std::string, bool>& status) {
  std::vector<SessionRow> rows;
  rows.reserve(csv_rows.size());
  for (const letbe::bd::CalibrationPairRow& csv_row : csv_rows) {
    SessionRow row;
    row.label = csv_row.label;
    row.source_x = csv_row.pixel_x;
    row.source_y = csv_row.pixel_y;
    row.robot_x = csv_row.robot_x;
    row.robot_y = csv_row.robot_y;
    row.robot_z = csv_row.robot_z;
    row.robot_roll = csv_row.robot_roll;
    row.robot_pitch = csv_row.robot_pitch;
    row.robot_yaw = csv_row.robot_yaw;
    const auto it = status.find(Trim(row.label));
    row.pose_needs_review = it != status.end() && it->second;
    rows.push_back(row);
  }
  return rows;
}

}  // namespace

const char* AreaPrefix(CalibrationArea area) {
  return area == CalibrationArea::kPlace ? "place" : "pick";
}

std::optional<SessionPaths> CreateSession(const std::filesystem::path& bd_rect_root,
                                          CalibrationArea area,
                                          const std::string& timestamp,
                                          std::string* error) {
  if (timestamp.empty()) {
    if (error != nullptr) {
      *error = "timestamp is empty";
    }
    return std::nullopt;
  }

  SessionPaths paths = MakePaths(bd_rect_root, area, timestamp);
  try {
    std::filesystem::create_directories(paths.frames);
  } catch (const std::exception& e) {
    if (error != nullptr) {
      *error = std::string("failed to create session directories: ") + e.what();
    }
    return std::nullopt;
  }

  if (!letbe::bd::SaveCalibrationRows(paths.pairs_csv, {})) {
    if (error != nullptr) {
      *error = "failed to create pairs csv: " + paths.pairs_csv.string();
    }
    return std::nullopt;
  }
  if (!SaveStatus(paths.row_status_csv, {}, error)) {
    return std::nullopt;
  }

  {
    std::ofstream(paths.extraction_report) << "{}\n";
    std::ofstream(paths.fit_report) << "{}\n";
    std::ofstream(paths.operation_log, std::ios::app);
  }
  AppendOperationLog(paths, "create_session", "", paths.root.string());
  return paths;
}

bool LoadSessionRows(const SessionPaths& paths,
                     std::vector<SessionRow>* rows,
                     std::string* error) {
  if (rows == nullptr) {
    if (error != nullptr) {
      *error = "rows output is null";
    }
    return false;
  }
  const std::vector<letbe::bd::CalibrationPairRow> csv_rows =
      letbe::bd::LoadCalibrationRows(paths.pairs_csv);
  *rows = ToSessionRows(csv_rows, LoadStatus(paths.row_status_csv));
  return true;
}

bool UpsertSourcePoint(const SessionPaths& paths,
                       const std::string& label,
                       double source_x,
                       double source_y,
                       bool* pose_needs_review,
                       std::string* error) {
  if (!std::isfinite(source_x) || !std::isfinite(source_y)) {
    if (error != nullptr) {
      *error = "source point must be finite";
    }
    return false;
  }

  std::vector<letbe::bd::CalibrationPairRow> rows =
      letbe::bd::LoadCalibrationRows(paths.pairs_csv);
  letbe::bd::CalibrationPairRow* row =
      letbe::bd::FindOrCreateCalibrationRow(&rows, label);
  if (row == nullptr) {
    if (error != nullptr) {
      *error = "failed to create row";
    }
    return false;
  }

  const bool needs_review = HasRobotPose(*row);
  row->pixel_x = source_x;
  row->pixel_y = source_y;

  if (!letbe::bd::SaveCalibrationRows(paths.pairs_csv, rows)) {
    if (error != nullptr) {
      *error = "failed to save pairs csv: " + paths.pairs_csv.string();
    }
    return false;
  }

  std::map<std::string, bool> status = LoadStatus(paths.row_status_csv);
  status[Trim(label)] = needs_review;
  if (!SaveStatus(paths.row_status_csv, status, error)) {
    return false;
  }

  if (pose_needs_review != nullptr) {
    *pose_needs_review = needs_review;
  }
  AppendOperationLog(paths, "upsert_source", label,
                     "source_x=" + std::to_string(source_x) +
                         ",source_y=" + std::to_string(source_y));
  return true;
}

bool UpsertRobotPose(const SessionPaths& paths,
                     const std::string& label,
                     const std::array<double, 6>& pose,
                     std::string* error) {
  for (const double value : pose) {
    if (!std::isfinite(value)) {
      if (error != nullptr) {
        *error = "robot pose must be finite";
      }
      return false;
    }
  }

  std::vector<letbe::bd::CalibrationPairRow> rows =
      letbe::bd::LoadCalibrationRows(paths.pairs_csv);
  letbe::bd::CalibrationPairRow* row =
      letbe::bd::FindOrCreateCalibrationRow(&rows, label);
  if (row == nullptr) {
    if (error != nullptr) {
      *error = "failed to create row";
    }
    return false;
  }

  row->robot_x = pose[0];
  row->robot_y = pose[1];
  row->robot_z = pose[2];
  row->robot_roll = pose[3];
  row->robot_pitch = pose[4];
  row->robot_yaw = pose[5];

  if (!letbe::bd::SaveCalibrationRows(paths.pairs_csv, rows)) {
    if (error != nullptr) {
      *error = "failed to save pairs csv: " + paths.pairs_csv.string();
    }
    return false;
  }

  std::map<std::string, bool> status = LoadStatus(paths.row_status_csv);
  status[Trim(label)] = false;
  if (!SaveStatus(paths.row_status_csv, status, error)) {
    return false;
  }

  AppendOperationLog(paths, "upsert_robot_pose", label, "pose overwritten");
  return true;
}

bool InitPlaceTemplate(const SessionPaths& paths, std::string* error) {
  if (paths.area != CalibrationArea::kPlace) {
    if (error != nullptr) {
      *error = "place template can only initialize a place session";
    }
    return false;
  }

  const std::vector<std::pair<double, double>> coordinates = {
      {0.0, 0.0}, {0.0, 4.0}, {0.0, 9.0},
      {7.0, 0.0}, {7.0, 4.0}, {7.0, 9.0},
      {13.0, 0.0}, {13.0, 4.0}, {13.0, 9.0},
  };

  std::vector<letbe::bd::CalibrationPairRow> rows;
  rows.reserve(coordinates.size());
  for (std::size_t i = 0; i < coordinates.size(); ++i) {
    std::ostringstream label;
    label << "p" << std::setw(2) << std::setfill('0') << (i + 1);
    letbe::bd::CalibrationPairRow row;
    row.label = label.str();
    row.pixel_x = coordinates[i].first;
    row.pixel_y = coordinates[i].second;
    rows.push_back(row);
  }

  if (!letbe::bd::SaveCalibrationRows(paths.pairs_csv, rows)) {
    if (error != nullptr) {
      *error = "failed to save place template: " + paths.pairs_csv.string();
    }
    return false;
  }
  if (!SaveStatus(paths.row_status_csv, {}, error)) {
    return false;
  }
  AppendOperationLog(paths, "init_place_template", "", "default 9 points");
  return true;
}

}  // namespace calibration
}  // namespace letbe
