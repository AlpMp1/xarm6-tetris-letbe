#pragma once

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace letbe {
namespace calibration {

enum class CalibrationArea {
  kPick,
  kPlace,
};

struct SessionPaths {
  CalibrationArea area = CalibrationArea::kPick;
  std::string session_id;
  std::filesystem::path root;
  std::filesystem::path frames;
  std::filesystem::path pairs_csv;
  std::filesystem::path row_status_csv;
  std::filesystem::path extraction_report;
  std::filesystem::path fit_report;
  std::filesystem::path operation_log;
};

struct SessionRow {
  std::string label;
  std::optional<double> source_x;
  std::optional<double> source_y;
  std::optional<double> robot_x;
  std::optional<double> robot_y;
  std::optional<double> robot_z;
  std::optional<double> robot_roll;
  std::optional<double> robot_pitch;
  std::optional<double> robot_yaw;
  bool pose_needs_review = false;
};

const char* AreaPrefix(CalibrationArea area);

std::optional<SessionPaths> CreateSession(const std::filesystem::path& bd_rect_root,
                                          CalibrationArea area,
                                          const std::string& timestamp,
                                          std::string* error);

bool LoadSessionRows(const SessionPaths& paths,
                     std::vector<SessionRow>* rows,
                     std::string* error);

bool UpsertSourcePoint(const SessionPaths& paths,
                       const std::string& label,
                       double source_x,
                       double source_y,
                       bool* pose_needs_review,
                       std::string* error);

bool UpsertRobotPose(const SessionPaths& paths,
                     const std::string& label,
                     const std::array<double, 6>& pose,
                     std::string* error);

bool InitPlaceTemplate(const SessionPaths& paths, std::string* error);

}  // namespace calibration
}  // namespace letbe
