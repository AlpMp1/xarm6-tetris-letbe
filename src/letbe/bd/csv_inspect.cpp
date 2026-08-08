#include "bd_csv_utils.h"

#include <algorithm>
#include <iostream>
#include <set>
#include <string>

namespace {

void PrintUsage() {
  std::cout << "Usage: bd_csv_inspect --input <pairs.csv>\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string input_path;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--input" && i + 1 < argc) {
      input_path = argv[++i];
    } else if (arg == "--help" || arg == "-h") {
      PrintUsage();
      return 0;
    } else {
      std::cerr << "Unknown argument: " << arg << "\n";
      PrintUsage();
      return 1;
    }
  }

  if (input_path.empty()) {
    PrintUsage();
    return 1;
  }

  const auto rows = letbe::bd::LoadCalibrationRows(input_path);
  if (rows.empty()) {
    std::cerr << "[bd_csv_inspect] no rows found in " << input_path << "\n";
    return 1;
  }

  // The inspector is intentionally conservative:
  // it does not try to guess the transform for you, it only reports whether the
  // CSV has enough structure and enough spread to be worth fitting.
  std::set<std::string> labels;
  std::set<std::string> duplicate_labels;
  int valid_planar_pairs = 0;
  int valid_height_pairs = 0;
  bool has_any_pixel = false;
  bool has_any_robot_xy = false;
  double min_source_x = 0.0;
  double max_source_x = 0.0;
  double min_source_y = 0.0;
  double max_source_y = 0.0;
  bool have_source_bounds = false;
  double min_robot_x = 0.0;
  double max_robot_x = 0.0;
  double min_robot_y = 0.0;
  double max_robot_y = 0.0;
  bool have_robot_xy_bounds = false;
  double min_robot_z = 0.0;
  double max_robot_z = 0.0;
  bool have_robot_z_bounds = false;

  for (const auto& row : rows) {
    if (!labels.insert(row.label).second) {
      duplicate_labels.insert(row.label);
    }

    const bool has_source = row.pixel_x.has_value() && row.pixel_y.has_value();
    const bool has_robot_xy = row.robot_x.has_value() && row.robot_y.has_value();
    const bool has_robot_z = row.robot_z.has_value();
    has_any_pixel = has_any_pixel || has_source;
    has_any_robot_xy = has_any_robot_xy || has_robot_xy;

    if (has_source && has_robot_xy) {
      ++valid_planar_pairs;
      const double sx = *row.pixel_x;
      const double sy = *row.pixel_y;
      if (!have_source_bounds) {
        min_source_x = max_source_x = sx;
        min_source_y = max_source_y = sy;
        have_source_bounds = true;
      } else {
        min_source_x = std::min(min_source_x, sx);
        max_source_x = std::max(max_source_x, sx);
        min_source_y = std::min(min_source_y, sy);
        max_source_y = std::max(max_source_y, sy);
      }
    }
    if (has_robot_xy) {
      const double rx = *row.robot_x;
      const double ry = *row.robot_y;
      if (!have_robot_xy_bounds) {
        min_robot_x = max_robot_x = rx;
        min_robot_y = max_robot_y = ry;
        have_robot_xy_bounds = true;
      } else {
        min_robot_x = std::min(min_robot_x, rx);
        max_robot_x = std::max(max_robot_x, rx);
        min_robot_y = std::min(min_robot_y, ry);
        max_robot_y = std::max(max_robot_y, ry);
      }
    }
    if (has_robot_z) {
      const double rz = *row.robot_z;
      if (!have_robot_z_bounds) {
        min_robot_z = max_robot_z = rz;
        have_robot_z_bounds = true;
      } else {
        min_robot_z = std::min(min_robot_z, rz);
        max_robot_z = std::max(max_robot_z, rz);
      }
    }
    if (has_robot_xy && has_robot_z) {
      ++valid_height_pairs;
    }
  }

  std::cout << "[bd_csv_inspect] rows=" << rows.size() << "\n";
  std::cout << "[bd_csv_inspect] valid_planar_pairs=" << valid_planar_pairs << "\n";
  std::cout << "[bd_csv_inspect] valid_height_pairs=" << valid_height_pairs << "\n";
  std::cout << "[bd_csv_inspect] labels_unique=" << duplicate_labels.empty() << "\n";
  std::cout << "[bd_csv_inspect] has_source_columns=" << has_any_pixel << "\n";
  std::cout << "[bd_csv_inspect] has_robot_xy_columns=" << has_any_robot_xy << "\n";

  if (have_source_bounds) {
    std::cout << "[bd_csv_inspect] source_bounds=("
              << min_source_x << "," << min_source_y << ") -> ("
              << max_source_x << "," << max_source_y << ")\n";
  }
  if (have_robot_xy_bounds) {
    std::cout << "[bd_csv_inspect] robot_xy_bounds=("
              << min_robot_x << "," << min_robot_y << ") -> ("
              << max_robot_x << "," << max_robot_y << ")\n";
  }
  if (have_robot_z_bounds) {
    std::cout << "[bd_csv_inspect] robot_z_bounds=("
              << min_robot_z << ") -> (" << max_robot_z << ")\n";
  }

  if (!duplicate_labels.empty()) {
    std::cout << "[bd_csv_inspect] duplicate_labels_begin\n";
    for (const auto& label : duplicate_labels) {
      std::cout << "  " << label << "\n";
    }
    std::cout << "[bd_csv_inspect] duplicate_labels_end\n";
  }

  std::cout << "[bd_csv_inspect] recommendation: planar fit needs at least 3 affine points or 4 homography points\n";
  std::cout << "[bd_csv_inspect] recommendation: practical calibration usually wants 9~15 well-spread points\n";
  return 0;
}
