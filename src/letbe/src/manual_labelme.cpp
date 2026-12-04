#include "letbe/manual_labelme.h"

#include <cmath>
#include <fstream>
#include <sstream>

#include <orbbec_camera/json.hpp>

namespace letbe {
namespace {

using nlohmann::json;

bool ColorFromLabel(const std::string& label, PieceColor* color) {
  if (color == nullptr) {
    return false;
  }
  for (PieceColor candidate : ManagedPieceColors()) {
    if (label == PieceColorToString(candidate)) {
      *color = candidate;
      return true;
    }
  }
  return false;
}

bool ParseBoolToken(const std::string& value, bool* parsed) {
  if (parsed == nullptr) {
    return false;
  }
  if (value == "true" || value == "1") {
    *parsed = true;
    return true;
  }
  if (value == "false" || value == "0") {
    *parsed = false;
    return true;
  }
  return false;
}

ManualTargetMetadata ParseMetadata(const std::string& description) {
  ManualTargetMetadata metadata;
  std::istringstream stream(description);
  std::string token;
  bool has_pick_x = false;
  bool has_pick_y = false;
  while (stream >> token) {
    const auto split = token.find('=');
    if (split == std::string::npos) {
      continue;
    }
    const std::string key = token.substr(0, split);
    const std::string value = token.substr(split + 1);
    try {
      if (key == "letbe_raw") {
        metadata.raw_status_code = std::stoi(value);
        metadata.has_raw_status_code = true;
      } else if (key == "letbe_status") {
        metadata.status_code = std::stoi(value);
        metadata.has_status_code = true;
      } else if (key == "letbe_updown") {
        bool parsed = false;
        if (ParseBoolToken(value, &parsed)) {
          metadata.updown = parsed;
          metadata.has_updown = true;
        }
      } else if (key == "letbe_rect_angle") {
        metadata.rect_angle = std::stod(value);
        metadata.has_rect_angle = true;
      } else if (key == "letbe_pick_x") {
        metadata.pick_point.x = std::stod(value);
        has_pick_x = std::isfinite(metadata.pick_point.x);
      } else if (key == "letbe_pick_y") {
        metadata.pick_point.y = std::stod(value);
        has_pick_y = std::isfinite(metadata.pick_point.y);
      } else if (key == "letbe_yaw_rad") {
        metadata.yaw_rad = std::stod(value);
        metadata.has_yaw_rad = true;
      } else if (key == "letbe_points_hash") {
        metadata.polygon_hash = value;
        metadata.has_polygon_hash = !value.empty();
      }
    } catch (const std::exception&) {
      continue;
    }
  }
  metadata.has_pick_point = has_pick_x && has_pick_y;
  return metadata;
}

bool ShapePoints(const json& shape,
                 std::vector<cv::Point2d>* points,
                 std::string* error) {
  if (points == nullptr) {
    return false;
  }
  points->clear();
  if (!shape.contains("points") || !shape["points"].is_array()) {
    if (error != nullptr) {
      *error = "LabelMe shape missing points";
    }
    return false;
  }
  for (const json& item : shape["points"]) {
    if (!item.is_array() || item.size() < 2 ||
        !item[0].is_number() || !item[1].is_number()) {
      if (error != nullptr) {
        *error = "LabelMe point must be [x, y]";
      }
      return false;
    }
    const double x = item[0].get<double>();
    const double y = item[1].get<double>();
    if (!std::isfinite(x) || !std::isfinite(y)) {
      if (error != nullptr) {
        *error = "LabelMe point contains non-finite coordinate";
      }
      return false;
    }
    points->emplace_back(x, y);
  }
  if (points->size() < 3) {
    if (error != nullptr) {
      *error = "LabelMe polygon needs at least 3 points";
    }
    return false;
  }
  return true;
}

cv::Scalar ColorStroke(PieceColor color) {
  switch (color) {
    case PieceColor::YELLOW:
      return cv::Scalar(0, 255, 255);
    case PieceColor::PURPLE:
      return cv::Scalar(255, 0, 255);
    case PieceColor::GREEN:
      return cv::Scalar(0, 255, 0);
    case PieceColor::BLUE:
      return cv::Scalar(255, 0, 0);
    case PieceColor::ORANGE:
      return cv::Scalar(0, 165, 255);
    case PieceColor::BROWN:
      return cv::Scalar(42, 42, 165);
    case PieceColor::RED:
      return cv::Scalar(0, 0, 255);
    default:
      return cv::Scalar(255, 255, 255);
  }
}

}  // namespace

bool LoadManualLabelmeTargets(const std::string& json_path,
                              const AppConfig& config,
                              ManualLabelmeResult* result,
                              std::string* error) {
  if (result == nullptr) {
    if (error != nullptr) {
      *error = "result pointer is null";
    }
    return false;
  }
  *result = ManualLabelmeResult();

  std::ifstream input(json_path);
  if (!input.is_open()) {
    if (error != nullptr) {
      *error = "cannot open LabelMe JSON: " + json_path;
    }
    return false;
  }

  json root;
  try {
    input >> root;
  } catch (const std::exception& e) {
    if (error != nullptr) {
      *error = std::string("invalid LabelMe JSON: ") + e.what();
    }
    return false;
  }
  if (!root.contains("shapes") || !root["shapes"].is_array()) {
    if (error != nullptr) {
      *error = "LabelMe JSON missing shapes array";
    }
    return false;
  }

  TargetDetector detector(config.vision, config.strategy);
  int shape_index = 0;
  for (const json& shape : root["shapes"]) {
    ++shape_index;
    const std::string shape_type =
        shape.value("shape_type", std::string("polygon"));
    if (!shape_type.empty() && shape_type != "polygon") {
      result->warnings.push_back("skip shape " + std::to_string(shape_index) +
                                 ": unsupported shape_type " + shape_type);
      continue;
    }
    const std::string label = shape.value("label", std::string());
    PieceColor color = PieceColor::UNKNOWN;
    if (!ColorFromLabel(label, &color)) {
      if (error != nullptr) {
        *error = "unsupported LabelMe color: " + label;
      }
      return false;
    }
    std::vector<cv::Point2d> points;
    if (!ShapePoints(shape, &points, error)) {
      if (error != nullptr) {
        *error = "shape " + std::to_string(shape_index) + ": " + *error;
      }
      return false;
    }
    const ManualTargetMetadata metadata =
        ParseMetadata(shape.value("description", std::string()));
    Target target;
    std::vector<std::string> shape_warnings;
    if (!detector.CreateManualTarget(points, color, metadata, &target,
                                     &shape_warnings)) {
      if (error != nullptr) {
        *error = "shape " + std::to_string(shape_index) +
                 ": failed to build manual target";
      }
      return false;
    }
    for (const std::string& warning : shape_warnings) {
      result->warnings.push_back("shape " + std::to_string(shape_index) + ": " +
                                 warning);
    }
    result->targets_by_color[color].push_back(target);
    ++result->total_targets;
  }

  return true;
}

void DrawManualLabelmeTargets(const ManualLabelmeResult& result,
                              cv::Mat* annotated) {
  if (annotated == nullptr || annotated->empty()) {
    return;
  }
  for (PieceColor color : ManagedPieceColors()) {
    const auto it = result.targets_by_color.find(color);
    if (it == result.targets_by_color.end()) {
      continue;
    }
    for (const Target& target : it->second) {
      cv::Point2f points[4];
      target.rect.points(points);
      const bool orientation_blocked =
          target.top_face.attempted && !target.top_face.success;
      const cv::Scalar stroke =
          orientation_blocked ? cv::Scalar(0, 0, 255)
                              : ColorStroke(color);
      for (int i = 0; i < 4; ++i) {
        cv::line(*annotated, points[i], points[(i + 1) % 4], stroke, 2,
                 cv::LINE_AA);
      }
      if (orientation_blocked) {
        cv::putText(*annotated,
                    PieceColorToString(color) + ":BLOCKED:" +
                        ToCString(target.top_face.failure_code),
                    target.rect.center + cv::Point2f(5.0f, -5.0f),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, stroke, 1, cv::LINE_AA);
        continue;
      }
      cv::circle(*annotated, target.pick_point, 6, cv::Scalar(255, 255, 255),
                 -1, cv::LINE_AA);
      cv::putText(*annotated, PieceColorToString(color) + ":MANUAL",
                  target.rect.center + cv::Point2f(5.0f, -5.0f),
                  cv::FONT_HERSHEY_SIMPLEX, 0.45, stroke, 1, cv::LINE_AA);
    }
  }
}

std::string ManualLabelmeCountsSummary(const ManualLabelmeResult& result) {
  std::ostringstream out;
  bool first = true;
  for (PieceColor color : ManagedPieceColors()) {
    const auto it = result.targets_by_color.find(color);
    const int count =
        it == result.targets_by_color.end() ? 0 : static_cast<int>(it->second.size());
    if (!first) {
      out << ", ";
    }
    first = false;
    out << PieceColorToString(color) << "=" << count;
  }
  return out.str();
}

int ManualLabelmeExpectedTotal(const std::string& json_path, int fallback) {
  if (json_path.empty()) {
    return fallback;
  }
  std::ifstream input(json_path);
  if (!input.is_open()) {
    return fallback;
  }
  json root;
  try {
    input >> root;
  } catch (const std::exception&) {
    return fallback;
  }
  if (root.is_object() && root.contains("letbe_expected_total") &&
      root["letbe_expected_total"].is_number_integer()) {
    const int value = root["letbe_expected_total"].get<int>();
    if (value > 0) {
      return value;
    }
  }
  return fallback;
}

std::string ManualLabelmeOrientationSummary(const ManualLabelmeResult& result) {
  std::ostringstream out;
  bool first_color = true;
  for (PieceColor color : ManagedPieceColors()) {
    const auto it = result.targets_by_color.find(color);
    if (it == result.targets_by_color.end() || it->second.empty()) {
      continue;
    }
    if (!first_color) {
      out << "; ";
    }
    first_color = false;
    out << PieceColorToString(color) << "=";
    bool first = true;
    for (const Target& target : it->second) {
      if (!first) {
        out << ",";
      }
      first = false;
      out << "s" << target.status_code
          << (target.updown ? "U" : "D")
          << (target.top_face.success ? "" : ":BLOCKED");
    }
  }
  return out.str();
}

}  // namespace letbe
