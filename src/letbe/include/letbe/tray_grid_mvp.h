#pragma once

#include <iosfwd>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace letbe {
namespace calibration {

struct TrayGridOptions {
  int expected_columns = 10;
  int expected_rows = 14;
  double min_area_px = 12.0;
  double max_area_px = 180.0;
  double min_axis_ratio = 0.45;
  double min_neighbor_spacing_px = 20.0;
  double max_neighbor_spacing_px = 40.0;
  double radial_min_radius_px = 2.5;
  double radial_max_radius_px = 6.5;
  double radial_min_gradient = 15.0;
  double radial_min_alignment = 0.65;
  double radial_max_shift_px = 2.0;
  double max_spacing_relative_error = 0.20;
  double max_grid_residual_px = 2.0;
};

struct TrayGridPoint {
  int grid_x = -1;
  int grid_y = -1;
  cv::Point2d center;
  cv::RotatedRect ellipse;
  double fit_residual_px = 0.0;
};

struct TrayGridResult {
  bool ok = false;
  std::string status = "NO_GRID";
  int candidate_count = 0;
  int row_candidate_count = 0;
  int selected_row_count = 0;
  int grid_candidate_count = 0;
  int columns = 0;
  int rows = 0;
  double mean_x_spacing_px = 0.0;
  double mean_y_spacing_px = 0.0;
  double max_grid_residual_px = 0.0;
  cv::Matx33d grid_to_pixel = cv::Matx33d::eye();
  std::vector<TrayGridPoint> points;
  cv::Mat candidate_mask;
};

TrayGridResult DetectTrayGrid(
    const cv::Mat& bgr,
    const TrayGridOptions& options = TrayGridOptions{});

bool MapTrayGridPoint(const TrayGridResult& result,
                      double grid_x,
                      double grid_y,
                      cv::Point2d* pixel,
                      std::string* error);

cv::Mat DrawTrayGridResult(const cv::Mat& bgr,
                           const TrayGridResult& result,
                           int selected_grid_x = -1,
                           int selected_grid_y = -1);

bool WriteTrayGridCsv(const TrayGridResult& result, std::ostream& output);

}  // namespace calibration
}  // namespace letbe
