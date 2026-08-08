#include "letbe/tray_grid_mvp.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <numeric>
#include <ostream>
#include <set>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace letbe {
namespace calibration {
namespace {

double MajorAxis(const cv::RotatedRect& ellipse) {
  return std::max<double>(ellipse.size.width, ellipse.size.height);
}

double MinorAxis(const cv::RotatedRect& ellipse) {
  return std::min<double>(ellipse.size.width, ellipse.size.height);
}

std::vector<cv::RotatedRect> ExtractCandidates(
    const cv::Mat& bgr,
    const TrayGridOptions& options,
    double threshold_offset,
    cv::Mat* candidate_mask) {
  cv::Mat gray;
  cv::Mat blurred;
  cv::Mat blackhat;
  cv::Mat binary;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  cv::GaussianBlur(gray, blurred, cv::Size(3, 3), 0.0);
  const cv::Mat kernel =
      cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(17, 17));
  cv::morphologyEx(blurred, blackhat, cv::MORPH_BLACKHAT, kernel);
  const double otsu_threshold =
      cv::threshold(blackhat, binary, 0, 255,
                    cv::THRESH_BINARY | cv::THRESH_OTSU);
  if (threshold_offset > 0.0) {
    cv::threshold(blackhat, binary,
                  std::max(0.0, otsu_threshold - threshold_offset), 255,
                  cv::THRESH_BINARY);
  }
  cv::morphologyEx(
      binary, binary, cv::MORPH_CLOSE,
      cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3)));

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary.clone(), contours, cv::RETR_EXTERNAL,
                   cv::CHAIN_APPROX_NONE);

  std::vector<cv::RotatedRect> candidates;
  *candidate_mask = cv::Mat::zeros(bgr.size(), CV_8UC1);
  for (const std::vector<cv::Point>& contour : contours) {
    const double area = std::abs(cv::contourArea(contour));
    if (contour.size() < 5 || area < options.min_area_px ||
        area > options.max_area_px) {
      continue;
    }
    const cv::RotatedRect ellipse = cv::fitEllipse(contour);
    const double major = MajorAxis(ellipse);
    const double minor = MinorAxis(ellipse);
    if (major <= 0.0 || minor / major < options.min_axis_ratio) {
      continue;
    }
    candidates.push_back(ellipse);
    cv::ellipse(*candidate_mask, ellipse, cv::Scalar::all(255), cv::FILLED,
                cv::LINE_8);
  }
  return candidates;
}

cv::RotatedRect NearestEllipse(
    const cv::Point2f& center,
    const std::vector<cv::RotatedRect>& candidates) {
  const auto nearest = std::min_element(
      candidates.begin(), candidates.end(),
      [&center](const cv::RotatedRect& a, const cv::RotatedRect& b) {
        return cv::norm(a.center - center) < cv::norm(b.center - center);
      });
  return nearest == candidates.end()
             ? cv::RotatedRect(center, cv::Size2f(), 0.0F)
             : *nearest;
}

struct RowHypothesis {
  std::vector<std::size_t> indices;
  double mean_y = 0.0;
  double score = 0.0;
};

std::vector<RowHypothesis> FindHorizontalRows(
    const std::vector<cv::RotatedRect>& candidates,
    const TrayGridOptions& options) {
  std::vector<RowHypothesis> hypotheses;
  const double min_span =
      (options.expected_columns - 1) * options.min_neighbor_spacing_px;
  const double max_span =
      (options.expected_columns - 1) * options.max_neighbor_spacing_px;
  const double match_radius = 4.0;

  for (std::size_t i = 0; i < candidates.size(); ++i) {
    for (std::size_t j = i + 1; j < candidates.size(); ++j) {
      std::size_t left = i;
      std::size_t right = j;
      if (candidates[left].center.x > candidates[right].center.x) {
        std::swap(left, right);
      }
      const cv::Point2f delta =
          candidates[right].center - candidates[left].center;
      if (delta.x < min_span || delta.x > max_span ||
          std::abs(delta.y) > 0.5 * options.max_neighbor_spacing_px) {
        continue;
      }

      RowHypothesis hypothesis;
      std::set<std::size_t> used;
      double y_sum = 0.0;
      bool complete = true;
      for (int column = 0; column < options.expected_columns; ++column) {
        const float fraction = static_cast<float>(column) /
                               static_cast<float>(options.expected_columns - 1);
        const cv::Point2f predicted =
            candidates[left].center + fraction * delta;
        double nearest_distance = std::numeric_limits<double>::infinity();
        std::size_t nearest_index = candidates.size();
        for (std::size_t candidate = 0; candidate < candidates.size();
             ++candidate) {
          if (used.count(candidate) != 0U) {
            continue;
          }
          const double distance =
              cv::norm(candidates[candidate].center - predicted);
          if (distance < nearest_distance) {
            nearest_distance = distance;
            nearest_index = candidate;
          }
        }
        if (nearest_index == candidates.size() ||
            nearest_distance > match_radius) {
          complete = false;
          break;
        }
        used.insert(nearest_index);
        hypothesis.indices.push_back(nearest_index);
        hypothesis.score += nearest_distance;
        y_sum += candidates[nearest_index].center.y;
      }
      if (!complete) {
        continue;
      }
      std::sort(hypothesis.indices.begin(), hypothesis.indices.end(),
                [&candidates](std::size_t a, std::size_t b) {
                  return candidates[a].center.x < candidates[b].center.x;
                });
      hypothesis.mean_y =
          y_sum / static_cast<double>(options.expected_columns);
      hypotheses.push_back(std::move(hypothesis));
    }
  }

  std::sort(hypotheses.begin(), hypotheses.end(),
            [](const RowHypothesis& a, const RowHypothesis& b) {
              return a.mean_y < b.mean_y;
            });
  std::vector<RowHypothesis> unique_rows;
  for (const RowHypothesis& hypothesis : hypotheses) {
    auto existing = std::find_if(
        unique_rows.begin(), unique_rows.end(),
        [&hypothesis](const RowHypothesis& row) {
          return std::abs(row.mean_y - hypothesis.mean_y) <= 5.0;
        });
    if (existing == unique_rows.end()) {
      unique_rows.push_back(hypothesis);
    } else if (hypothesis.score < existing->score) {
      *existing = hypothesis;
    }
  }
  std::sort(unique_rows.begin(), unique_rows.end(),
            [](const RowHypothesis& a, const RowHypothesis& b) {
              return a.mean_y < b.mean_y;
            });
  return unique_rows;
}

std::vector<RowHypothesis> SelectRegularRows(
    const std::vector<RowHypothesis>& rows,
    const TrayGridOptions& options) {
  if (rows.size() < static_cast<std::size_t>(options.expected_rows)) {
    return {};
  }
  const double match_radius = 5.0;
  std::vector<RowHypothesis> best;
  double best_score = std::numeric_limits<double>::infinity();
  for (std::size_t top = 0; top < rows.size(); ++top) {
    for (std::size_t bottom = top + 1; bottom < rows.size(); ++bottom) {
      const double span = rows[bottom].mean_y - rows[top].mean_y;
      const double spacing =
          span / static_cast<double>(options.expected_rows - 1);
      if (spacing < options.min_neighbor_spacing_px ||
          spacing > options.max_neighbor_spacing_px) {
        continue;
      }
      std::vector<RowHypothesis> selected;
      std::set<std::size_t> used;
      double score = 0.0;
      bool complete = true;
      for (int row = 0; row < options.expected_rows; ++row) {
        const double predicted = rows[top].mean_y + row * spacing;
        double nearest_distance = std::numeric_limits<double>::infinity();
        std::size_t nearest_index = rows.size();
        for (std::size_t candidate = 0; candidate < rows.size();
             ++candidate) {
          if (used.count(candidate) != 0U) {
            continue;
          }
          const double distance =
              std::abs(rows[candidate].mean_y - predicted);
          if (distance < nearest_distance) {
            nearest_distance = distance;
            nearest_index = candidate;
          }
        }
        if (nearest_index == rows.size() ||
            nearest_distance > match_radius) {
          complete = false;
          break;
        }
        used.insert(nearest_index);
        selected.push_back(rows[nearest_index]);
        score += nearest_distance + 0.01 * rows[nearest_index].score;
      }
      if (complete && score < best_score) {
        best_score = score;
        best = std::move(selected);
      }
    }
  }
  std::sort(best.begin(), best.end(),
            [](const RowHypothesis& a, const RowHypothesis& b) {
              return a.mean_y < b.mean_y;
            });
  return best;
}

cv::Point2f RefineRadialCenter(const cv::Mat& gradient_x,
                               const cv::Mat& gradient_y,
                               const cv::Point2f& seed,
                               const TrayGridOptions& options) {
  cv::Matx22d system = cv::Matx22d::zeros();
  cv::Vec2d right_hand_side(0.0, 0.0);
  int sample_count = 0;
  for (int y = cvFloor(seed.y - options.radial_max_radius_px);
       y <= cvCeil(seed.y + options.radial_max_radius_px); ++y) {
    for (int x = cvFloor(seed.x - options.radial_max_radius_px);
         x <= cvCeil(seed.x + options.radial_max_radius_px); ++x) {
      if (x < 0 || y < 0 || x >= gradient_x.cols || y >= gradient_x.rows) {
        continue;
      }
      const double dx = x - seed.x;
      const double dy = y - seed.y;
      const double radius = std::hypot(dx, dy);
      if (radius < options.radial_min_radius_px ||
          radius > options.radial_max_radius_px) {
        continue;
      }
      const double gx = gradient_x.at<float>(y, x);
      const double gy = gradient_y.at<float>(y, x);
      const double magnitude = std::hypot(gx, gy);
      if (magnitude < options.radial_min_gradient) {
        continue;
      }
      const double ux = gx / magnitude;
      const double uy = gy / magnitude;
      const double alignment =
          std::abs((ux * dx + uy * dy) / radius);
      if (alignment < options.radial_min_alignment) {
        continue;
      }

      const double projection_00 = 1.0 - ux * ux;
      const double projection_01 = -ux * uy;
      const double projection_11 = 1.0 - uy * uy;
      const double weight = magnitude * alignment * alignment;
      system(0, 0) += weight * projection_00;
      system(0, 1) += weight * projection_01;
      system(1, 0) += weight * projection_01;
      system(1, 1) += weight * projection_11;
      right_hand_side[0] +=
          weight * (projection_00 * x + projection_01 * y);
      right_hand_side[1] +=
          weight * (projection_01 * x + projection_11 * y);
      ++sample_count;
    }
  }
  if (sample_count < 8) {
    return seed;
  }
  cv::Vec2d refined;
  if (!cv::solve(system, right_hand_side, refined, cv::DECOMP_SVD) ||
      !std::isfinite(refined[0]) || !std::isfinite(refined[1])) {
    return seed;
  }
  const cv::Point2f center(static_cast<float>(refined[0]),
                           static_cast<float>(refined[1]));
  if (cv::norm(center - seed) > options.radial_max_shift_px) {
    return seed;
  }
  return center;
}

}  // namespace

TrayGridResult DetectTrayGrid(const cv::Mat& bgr,
                              const TrayGridOptions& options) {
  TrayGridResult result;
  if (bgr.empty() || bgr.type() != CV_8UC3 ||
      options.expected_columns <= 1 || options.expected_rows <= 1) {
    result.status = "INVALID_IMAGE";
    return result;
  }

  const int expected_count =
      options.expected_columns * options.expected_rows;
  std::vector<cv::RotatedRect> candidates =
      ExtractCandidates(bgr, options, 0.0, &result.candidate_mask);
  std::vector<RowHypothesis> row_candidates;
  std::vector<RowHypothesis> rows;
  const auto find_rows = [&]() {
    row_candidates.clear();
    rows.clear();
    if (candidates.size() < static_cast<std::size_t>(expected_count)) {
      return;
    }
    row_candidates = FindHorizontalRows(candidates, options);
    rows = SelectRegularRows(row_candidates, options);
  };
  find_rows();
  for (double threshold_offset = 1.0;
       rows.size() != static_cast<std::size_t>(options.expected_rows) &&
       threshold_offset <= 3.0;
       threshold_offset += 1.0) {
    candidates =
        ExtractCandidates(bgr, options, threshold_offset,
                          &result.candidate_mask);
    find_rows();
  }
  result.candidate_count = static_cast<int>(candidates.size());
  result.row_candidate_count = static_cast<int>(row_candidates.size());
  result.selected_row_count = static_cast<int>(rows.size());
  if (rows.size() != static_cast<std::size_t>(options.expected_rows)) {
    result.status = "INCOMPLETE_GRID";
    return result;
  }

  cv::Mat gray;
  cv::Mat gradient_x;
  cv::Mat gradient_y;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  cv::Sobel(gray, gradient_x, CV_32F, 1, 0, 3);
  cv::Sobel(gray, gradient_y, CV_32F, 0, 1, 3);

  std::vector<cv::Point2f> centers;
  centers.reserve(static_cast<std::size_t>(expected_count));
  for (const RowHypothesis& row : rows) {
    for (const std::size_t index : row.indices) {
      centers.push_back(RefineRadialCenter(
          gradient_x, gradient_y, candidates[index].center, options));
    }
  }
  result.grid_candidate_count = static_cast<int>(centers.size());

  double first_column_x = 0.0;
  double last_column_x = 0.0;
  for (int row = 0; row < options.expected_rows; ++row) {
    first_column_x += centers[static_cast<std::size_t>(
        row * options.expected_columns)].x;
    last_column_x += centers[static_cast<std::size_t>(
        row * options.expected_columns + options.expected_columns - 1)].x;
  }
  const bool columns_increase_right = last_column_x > first_column_x;

  double first_row_y = 0.0;
  double last_row_y = 0.0;
  for (int column = 0; column < options.expected_columns; ++column) {
    first_row_y += centers[static_cast<std::size_t>(column)].y;
    last_row_y += centers[static_cast<std::size_t>(
        (options.expected_rows - 1) * options.expected_columns + column)].y;
  }
  const bool rows_increase_down = last_row_y > first_row_y;

  std::vector<cv::Point2f> lattice_coordinates;
  lattice_coordinates.reserve(centers.size());
  result.points.reserve(centers.size());
  double x_spacing_sum = 0.0;
  double y_spacing_sum = 0.0;
  int x_spacing_count = 0;
  int y_spacing_count = 0;

  for (int row = 0; row < options.expected_rows; ++row) {
    for (int column = 0; column < options.expected_columns; ++column) {
      const std::size_t index = static_cast<std::size_t>(
          row * options.expected_columns + column);
      const int grid_x = columns_increase_right
                             ? options.expected_columns - 1 - column
                             : column;
      const int grid_y = rows_increase_down
                             ? options.expected_rows - 1 - row
                             : row;
      TrayGridPoint point;
      point.grid_x = grid_x;
      point.grid_y = grid_y;
      point.center = centers[index];
      point.ellipse = NearestEllipse(centers[index], candidates);
      result.points.push_back(point);
      lattice_coordinates.emplace_back(static_cast<float>(grid_x),
                                       static_cast<float>(grid_y));

      if (column + 1 < options.expected_columns) {
        x_spacing_sum += cv::norm(
            centers[index + 1] - centers[index]);
        ++x_spacing_count;
      }
      if (row + 1 < options.expected_rows) {
        y_spacing_sum += cv::norm(
            centers[index + options.expected_columns] - centers[index]);
        ++y_spacing_count;
      }
    }
  }

  const cv::Mat homography =
      cv::findHomography(lattice_coordinates, centers, 0);
  if (homography.empty()) {
    result.status = "NO_GRID";
    result.points.clear();
    return result;
  }
  std::vector<cv::Point2f> projected;
  cv::perspectiveTransform(lattice_coordinates, projected, homography);
  for (std::size_t i = 0; i < result.points.size(); ++i) {
    result.points[i].fit_residual_px =
        cv::norm(projected[i] - centers[i]);
    result.max_grid_residual_px =
        std::max(result.max_grid_residual_px,
                 result.points[i].fit_residual_px);
  }
  if (result.max_grid_residual_px > options.max_grid_residual_px) {
    result.status = "GRID_RESIDUAL_TOO_LARGE";
    result.points.clear();
    return result;
  }

  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      result.grid_to_pixel(row, column) =
          homography.at<double>(row, column);
    }
  }

  result.columns = options.expected_columns;
  result.rows = options.expected_rows;
  result.mean_x_spacing_px =
      x_spacing_sum / static_cast<double>(x_spacing_count);
  result.mean_y_spacing_px =
      y_spacing_sum / static_cast<double>(y_spacing_count);
  result.candidate_mask = cv::Mat::zeros(bgr.size(), CV_8UC1);
  for (const TrayGridPoint& point : result.points) {
    cv::ellipse(result.candidate_mask, point.ellipse, cv::Scalar::all(255),
                cv::FILLED, cv::LINE_8);
  }
  result.ok = true;
  result.status = "OK";
  return result;
}

bool MapTrayGridPoint(const TrayGridResult& result,
                      double grid_x,
                      double grid_y,
                      cv::Point2d* pixel,
                      std::string* error) {
  if (pixel == nullptr) {
    if (error != nullptr) {
      *error = "pixel output is null";
    }
    return false;
  }
  if (!result.ok || result.columns <= 1 || result.rows <= 1) {
    if (error != nullptr) {
      *error = "tray grid result is not valid";
    }
    return false;
  }
  if (!std::isfinite(grid_x) || !std::isfinite(grid_y)) {
    if (error != nullptr) {
      *error = "tray grid coordinate is not finite";
    }
    return false;
  }

  constexpr double kBoundaryTolerance = 1e-6;
  const double max_x = static_cast<double>(result.columns - 1);
  const double max_y = static_cast<double>(result.rows - 1);
  if (grid_x < -kBoundaryTolerance || grid_x > max_x + kBoundaryTolerance ||
      grid_y < -kBoundaryTolerance || grid_y > max_y + kBoundaryTolerance) {
    if (error != nullptr) {
      *error = "tray grid coordinate is out of range";
    }
    return false;
  }
  grid_x = std::clamp(grid_x, 0.0, max_x);
  grid_y = std::clamp(grid_y, 0.0, max_y);

  const cv::Vec3d projected =
      result.grid_to_pixel * cv::Vec3d(grid_x, grid_y, 1.0);
  if (!std::isfinite(projected[0]) || !std::isfinite(projected[1]) ||
      !std::isfinite(projected[2]) || std::abs(projected[2]) < 1e-12) {
    if (error != nullptr) {
      *error = "tray grid mapping produced an invalid pixel";
    }
    return false;
  }
  *pixel = cv::Point2d(projected[0] / projected[2],
                       projected[1] / projected[2]);
  return std::isfinite(pixel->x) && std::isfinite(pixel->y);
}

cv::Mat DrawTrayGridResult(const cv::Mat& bgr,
                           const TrayGridResult& result,
                           int selected_grid_x,
                           int selected_grid_y) {
  if (bgr.empty()) {
    return cv::Mat();
  }
  cv::Mat annotated = bgr.clone();
  if (!result.ok) {
    return annotated;
  }
  for (const TrayGridPoint& point : result.points) {
    const cv::Point pixel(cvRound(point.center.x), cvRound(point.center.y));
    if (pixel.x >= 0 && pixel.x < annotated.cols && pixel.y >= 0 &&
        pixel.y < annotated.rows) {
      annotated.at<cv::Vec3b>(pixel) = cv::Vec3b(0, 0, 255);
    }
  }
  const auto selected = std::find_if(
      result.points.begin(), result.points.end(),
      [selected_grid_x, selected_grid_y](const TrayGridPoint& point) {
        return point.grid_x == selected_grid_x &&
               point.grid_y == selected_grid_y;
      });
  if (selected != result.points.end()) {
    cv::circle(annotated,
               cv::Point(cvRound(selected->center.x),
                         cvRound(selected->center.y)),
               2, cv::Scalar(0, 0, 255), cv::FILLED, cv::LINE_8);
  }
  return annotated;
}

bool WriteTrayGridCsv(const TrayGridResult& result, std::ostream& output) {
  if (!result.ok || result.points.empty() || !output.good()) {
    return false;
  }
  std::vector<const TrayGridPoint*> ordered;
  ordered.reserve(result.points.size());
  for (const TrayGridPoint& point : result.points) {
    ordered.push_back(&point);
  }
  std::sort(ordered.begin(), ordered.end(),
            [](const TrayGridPoint* a, const TrayGridPoint* b) {
              if (a->grid_y != b->grid_y) {
                return a->grid_y < b->grid_y;
              }
              return a->grid_x < b->grid_x;
            });

  output << "grid_x,grid_y,pixel_x,pixel_y,major_axis_px,minor_axis_px,"
            "fit_residual_px,status\n";
  output << std::fixed << std::setprecision(3);
  for (const TrayGridPoint* point : ordered) {
    output << point->grid_x << ',' << point->grid_y << ','
           << point->center.x << ',' << point->center.y << ','
           << MajorAxis(point->ellipse) << ',' << MinorAxis(point->ellipse)
           << ',' << point->fit_residual_px << ",OK\n";
  }
  return output.good();
}

}  // namespace calibration
}  // namespace letbe
