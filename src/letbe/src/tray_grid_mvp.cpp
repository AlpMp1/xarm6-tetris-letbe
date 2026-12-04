#include "letbe/tray_grid_mvp.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <numeric>
#include <ostream>
#include <set>
#include <sstream>
#include <tuple>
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

struct AxisFit {
  bool ok = false;
  double origin = 0.0;
  double spacing = 0.0;
  int occupied = 0;
  int matched_values = 0;
  double median_distance = 0.0;
  std::vector<double> positions;
};

std::vector<double> CompressCoordinates(std::vector<double> values,
                                        double merge_distance) {
  std::sort(values.begin(), values.end());
  std::vector<double> compressed;
  std::vector<double> group;
  for (const double value : values) {
    if (group.empty()) {
      group.push_back(value);
      continue;
    }
    const double mean =
        std::accumulate(group.begin(), group.end(), 0.0) /
        static_cast<double>(group.size());
    if (std::abs(value - mean) <= merge_distance) {
      group.push_back(value);
    } else {
      compressed.push_back(mean);
      group.clear();
      group.push_back(value);
    }
  }
  if (!group.empty()) {
    compressed.push_back(std::accumulate(group.begin(), group.end(), 0.0) /
                         static_cast<double>(group.size()));
  }
  return compressed;
}

int NearestIndex(const std::vector<double>& values,
                 double query,
                 double* distance) {
  int best_index = -1;
  double best_distance = std::numeric_limits<double>::infinity();
  for (int index = 0; index < static_cast<int>(values.size()); ++index) {
    const double current = std::abs(values[static_cast<std::size_t>(index)] -
                                    query);
    if (current < best_distance) {
      best_distance = current;
      best_index = index;
    }
  }
  if (distance != nullptr) {
    *distance = best_distance;
  }
  return best_index;
}

AxisFit FitRegularAxis(const std::vector<double>& raw_values,
                       int expected_count,
                       const TrayGridOptions& options) {
  AxisFit best;
  if (raw_values.size() < 2U || expected_count <= 1) {
    return best;
  }
  const std::vector<double> values = CompressCoordinates(raw_values, 2.5);
  if (values.size() < 2U) {
    return best;
  }

  double best_score = -std::numeric_limits<double>::infinity();
  constexpr double kMatchTolerance = 7.0;
  for (std::size_t first = 0; first < values.size(); ++first) {
    for (std::size_t second = first + 1; second < values.size(); ++second) {
      const double span = values[second] - values[first];
      for (int grid_gap = 1; grid_gap < expected_count; ++grid_gap) {
        const double spacing = span / static_cast<double>(grid_gap);
        if (spacing < options.min_neighbor_spacing_px ||
            spacing > options.max_neighbor_spacing_px) {
          continue;
        }
        for (int first_grid = 0; first_grid + grid_gap < expected_count;
             ++first_grid) {
          const double origin =
              values[first] - static_cast<double>(first_grid) * spacing;
          std::vector<double> positions;
          positions.reserve(static_cast<std::size_t>(expected_count));
          for (int index = 0; index < expected_count; ++index) {
            positions.push_back(origin + static_cast<double>(index) * spacing);
          }

          std::vector<int> occupied(static_cast<std::size_t>(expected_count),
                                    0);
          std::vector<double> distances;
          distances.reserve(raw_values.size());
          int matched_values = 0;
          double matched_distance_sum = 0.0;
          for (const double value : raw_values) {
            double distance = 0.0;
            const int nearest = NearestIndex(positions, value, &distance);
            distances.push_back(distance);
            if (nearest >= 0 && distance <= kMatchTolerance) {
              occupied[static_cast<std::size_t>(nearest)] = 1;
              ++matched_values;
              matched_distance_sum += distance;
            }
          }
          const int occupied_count =
              std::accumulate(occupied.begin(), occupied.end(), 0);
          std::nth_element(distances.begin(),
                           distances.begin() + distances.size() / 2,
                           distances.end());
          const double median_distance = distances[distances.size() / 2];
          const double mean_matched_distance =
              matched_values > 0
                  ? matched_distance_sum / static_cast<double>(matched_values)
                  : 1000.0;
          const double score =
              1000.0 * occupied_count + 2.0 * matched_values -
              20.0 * mean_matched_distance - 2.0 * median_distance;
          if (score > best_score) {
            best_score = score;
            best.ok = true;
            best.origin = origin;
            best.spacing = spacing;
            best.occupied = occupied_count;
            best.matched_values = matched_values;
            best.median_distance = median_distance;
            best.positions = std::move(positions);
          }
        }
      }
    }
  }
  return best;
}

std::vector<cv::RotatedRect> SelectTrayLikeCandidateWindow(
    const cv::Size& image_size,
    const std::vector<cv::RotatedRect>& candidates,
    const TrayGridOptions& options) {
  const int expected_count =
      options.expected_columns * options.expected_rows;
  if (candidates.size() <= static_cast<std::size_t>(expected_count)) {
    return candidates;
  }

  cv::Mat point_map = cv::Mat::zeros(image_size, CV_8UC1);
  for (const cv::RotatedRect& candidate : candidates) {
    const int x = cvRound(candidate.center.x);
    const int y = cvRound(candidate.center.y);
    if (x >= 0 && y >= 0 && x < point_map.cols && y < point_map.rows) {
      point_map.at<uchar>(y, x) = 1;
    }
  }
  cv::Mat integral;
  cv::integral(point_map, integral, CV_32S);
  const auto rect_sum = [&integral](const cv::Rect& rect) {
    const int x0 = rect.x;
    const int y0 = rect.y;
    const int x1 = rect.x + rect.width;
    const int y1 = rect.y + rect.height;
    return integral.at<int>(y1, x1) - integral.at<int>(y0, x1) -
           integral.at<int>(y1, x0) + integral.at<int>(y0, x0);
  };

  cv::Rect best_rect;
  double best_score = -std::numeric_limits<double>::infinity();
  int best_count = 0;
  constexpr int kScanStepPx = 5;
  constexpr double kWindowPaddingPx = 12.0;
  for (double x_spacing = options.min_neighbor_spacing_px;
       x_spacing <= options.max_neighbor_spacing_px; x_spacing += 2.0) {
    const int width = cvRound(
        (options.expected_columns - 1) * x_spacing + 2.0 * kWindowPaddingPx);
    if (width <= 0 || width >= image_size.width) {
      continue;
    }
    for (double y_spacing = options.min_neighbor_spacing_px;
         y_spacing <= options.max_neighbor_spacing_px; y_spacing += 2.0) {
      const int height = cvRound(
          (options.expected_rows - 1) * y_spacing + 2.0 * kWindowPaddingPx);
      if (height <= 0 || height >= image_size.height) {
        continue;
      }
      for (int y = 0; y + height <= image_size.height; y += kScanStepPx) {
        for (int x = 0; x + width <= image_size.width; x += kScanStepPx) {
          const cv::Rect rect(x, y, width, height);
          const int count = rect_sum(rect);
          const double overfill =
              std::max(0, count - expected_count);
          const double underfill =
              std::max(0, expected_count - count);
          const double score =
              100.0 * std::min(count, expected_count) -
              25.0 * overfill - 0.5 * underfill;
          if (score > best_score) {
            best_score = score;
            best_rect = rect;
            best_count = count;
          }
        }
      }
    }
  }

  if (best_count < 70) {
    return candidates;
  }
  std::vector<cv::RotatedRect> selected;
  selected.reserve(candidates.size());
  for (const cv::RotatedRect& candidate : candidates) {
    if (best_rect.contains(cv::Point(cvRound(candidate.center.x),
                                     cvRound(candidate.center.y)))) {
      selected.push_back(candidate);
    }
  }
  if (selected.size() < 70U) {
    return candidates;
  }
  return selected;
}

std::vector<cv::RotatedRect> MergeNearbyCandidates(
    const std::vector<cv::RotatedRect>& candidates) {
  struct Cluster {
    cv::Point2f center_sum = cv::Point2f(0.0F, 0.0F);
    cv::Size2f size_sum = cv::Size2f(0.0F, 0.0F);
    float angle_sum = 0.0F;
    int count = 0;
  };
  std::vector<Cluster> clusters;
  constexpr double kMergeDistancePx = 16.0;
  for (const cv::RotatedRect& candidate : candidates) {
    int best_index = -1;
    double best_distance = std::numeric_limits<double>::infinity();
    for (int index = 0; index < static_cast<int>(clusters.size()); ++index) {
      const Cluster& cluster = clusters[static_cast<std::size_t>(index)];
      const cv::Point2f center =
          cluster.center_sum / static_cast<float>(cluster.count);
      const double distance = cv::norm(candidate.center - center);
      if (distance < best_distance) {
        best_distance = distance;
        best_index = index;
      }
    }
    if (best_index >= 0 && best_distance <= kMergeDistancePx) {
      Cluster& cluster = clusters[static_cast<std::size_t>(best_index)];
      cluster.center_sum += candidate.center;
      cluster.size_sum.width += candidate.size.width;
      cluster.size_sum.height += candidate.size.height;
      cluster.angle_sum += candidate.angle;
      ++cluster.count;
    } else {
      Cluster cluster;
      cluster.center_sum = candidate.center;
      cluster.size_sum = candidate.size;
      cluster.angle_sum = candidate.angle;
      cluster.count = 1;
      clusters.push_back(cluster);
    }
  }

  std::vector<cv::RotatedRect> merged;
  merged.reserve(clusters.size());
  for (const Cluster& cluster : clusters) {
    const float count = static_cast<float>(cluster.count);
    merged.emplace_back(cluster.center_sum / count,
                        cv::Size2f(cluster.size_sum.width / count,
                                   cluster.size_sum.height / count),
                        cluster.angle_sum / count);
  }
  return merged;
}

cv::Rect CandidateBounds(const cv::Size& image_size,
                         const std::vector<cv::RotatedRect>& candidates,
                         int padding) {
  if (candidates.empty()) {
    return cv::Rect();
  }
  double min_x = std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  for (const cv::RotatedRect& candidate : candidates) {
    min_x = std::min(min_x, static_cast<double>(candidate.center.x));
    min_y = std::min(min_y, static_cast<double>(candidate.center.y));
    max_x = std::max(max_x, static_cast<double>(candidate.center.x));
    max_y = std::max(max_y, static_cast<double>(candidate.center.y));
  }
  const int x0 = std::clamp(cvFloor(min_x) - padding, 0, image_size.width - 1);
  const int y0 = std::clamp(cvFloor(min_y) - padding, 0, image_size.height - 1);
  const int x1 = std::clamp(cvCeil(max_x) + padding, x0 + 1, image_size.width);
  const int y1 = std::clamp(cvCeil(max_y) + padding, y0 + 1, image_size.height);
  return cv::Rect(x0, y0, x1 - x0, y1 - y0);
}

std::vector<cv::RotatedRect> ExtractHoughTrayCircles(
    const cv::Mat& bgr,
    const std::vector<cv::RotatedRect>& tray_window_candidates,
    const TrayGridOptions& options) {
  const cv::Rect bounds =
      CandidateBounds(bgr.size(), tray_window_candidates, 12);
  if (bounds.empty()) {
    return {};
  }
  cv::Mat gray;
  cv::cvtColor(bgr(bounds), gray, cv::COLOR_BGR2GRAY);
  cv::Mat blurred;
  cv::medianBlur(gray, blurred, 5);
  std::vector<cv::Vec3f> circles;
  cv::HoughCircles(blurred, circles, cv::HOUGH_GRADIENT, 1.2,
                   std::max(14.0, 0.65 * options.min_neighbor_spacing_px),
                   60.0, 10.0, 3, 12);
  std::vector<cv::RotatedRect> result;
  result.reserve(circles.size());
  for (const cv::Vec3f& circle : circles) {
    const cv::Point2f center(bounds.x + circle[0], bounds.y + circle[1]);
    const float diameter = std::max(2.0F, 2.0F * circle[2]);
    result.emplace_back(center, cv::Size2f(diameter, diameter), 0.0F);
  }
  return result;
}

bool BuildTrayBodyMask(const cv::Mat& bgr, cv::Mat* tray_body_mask) {
  if (tray_body_mask == nullptr || bgr.empty()) {
    return false;
  }
  cv::Mat hsv;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

  double best_score = -std::numeric_limits<double>::infinity();
  cv::Mat best_component;
  for (const int max_value : {205, 215, 225}) {
    cv::Mat low_saturation;
    cv::inRange(hsv, cv::Scalar(0, 0, 80),
                cv::Scalar(180, 55, max_value), low_saturation);
    cv::morphologyEx(
        low_saturation, low_saturation, cv::MORPH_CLOSE,
        cv::getStructuringElement(cv::MORPH_RECT, cv::Size(15, 15)));
    cv::morphologyEx(
        low_saturation, low_saturation, cv::MORPH_OPEN,
        cv::getStructuringElement(cv::MORPH_RECT, cv::Size(7, 7)));

    cv::Mat labels;
    cv::Mat stats;
    cv::Mat centroids;
    const int component_count = cv::connectedComponentsWithStats(
        low_saturation, labels, stats, centroids, 8, CV_32S);
    for (int component = 1; component < component_count; ++component) {
      const int width = stats.at<int>(component, cv::CC_STAT_WIDTH);
      const int height = stats.at<int>(component, cv::CC_STAT_HEIGHT);
      const int area = stats.at<int>(component, cv::CC_STAT_AREA);
      if (area < 12000 || width < 250 || height < 300) {
        continue;
      }
      const double aspect =
          static_cast<double>(std::min(width, height)) /
          static_cast<double>(std::max(width, height));
      if (aspect < 0.55 || aspect > 1.0) {
        continue;
      }
      const double fill =
          static_cast<double>(area) /
          static_cast<double>(std::max(1, width * height));
      if (fill < 0.35) {
        continue;
      }
      const double cx = centroids.at<double>(component, 0);
      const double cy = centroids.at<double>(component, 1);
      const double center_penalty =
          0.001 * ((cx - 0.5 * bgr.cols) * (cx - 0.5 * bgr.cols) +
                   (cy - 0.5 * bgr.rows) * (cy - 0.5 * bgr.rows));
      const double score = static_cast<double>(area) - center_penalty;
      if (score > best_score) {
        best_score = score;
        best_component = labels == component;
      }
    }
  }
  if (best_component.empty()) {
    return false;
  }
  *tray_body_mask = best_component;
  return true;
}

int CountPointsInsideMask(const std::vector<cv::Point2f>& points,
                          const cv::Mat& mask) {
  int inside = 0;
  for (const cv::Point2f& point : points) {
    const int x = cvRound(point.x);
    const int y = cvRound(point.y);
    if (x >= 0 && y >= 0 && x < mask.cols && y < mask.rows &&
        mask.at<uchar>(y, x) != 0U) {
      ++inside;
    }
  }
  return inside;
}

double MeanPatchValue(const cv::Mat& image,
                      const cv::Point2f& point,
                      int radius) {
  const int center_x = cvRound(point.x);
  const int center_y = cvRound(point.y);
  if (center_x - radius < 0 || center_y - radius < 0 ||
      center_x + radius >= image.cols || center_y + radius >= image.rows) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const cv::Rect roi(center_x - radius, center_y - radius,
                     2 * radius + 1, 2 * radius + 1);
  return cv::mean(image(roi))[0];
}

cv::Point2d ProjectGridPoint(const cv::Mat& homography,
                             double grid_x,
                             double grid_y) {
  const cv::Matx33d h(homography.at<double>(0, 0),
                      homography.at<double>(0, 1),
                      homography.at<double>(0, 2),
                      homography.at<double>(1, 0),
                      homography.at<double>(1, 1),
                      homography.at<double>(1, 2),
                      homography.at<double>(2, 0),
                      homography.at<double>(2, 1),
                      homography.at<double>(2, 2));
  const cv::Vec3d projected = h * cv::Vec3d(grid_x, grid_y, 1.0);
  return cv::Point2d(projected[0] / projected[2],
                     projected[1] / projected[2]);
}

cv::Point2d OptimizeIntegerGridOffsetByHoleResponse(
    const cv::Mat& bgr,
    const cv::Mat& homography,
    const std::vector<cv::Point2f>& projected_points) {
  cv::Mat gray;
  cv::Mat blurred;
  cv::Mat blackhat;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  cv::GaussianBlur(gray, blurred, cv::Size(3, 3), 0.0);
  cv::morphologyEx(
      blurred, blackhat, cv::MORPH_BLACKHAT,
      cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(17, 17)));

  const cv::Point2d origin = ProjectGridPoint(homography, 0.0, 0.0);
  const cv::Point2d x_step = ProjectGridPoint(homography, 1.0, 0.0) - origin;
  const cv::Point2d y_step = ProjectGridPoint(homography, 0.0, 1.0) - origin;

  double best_rank = -std::numeric_limits<double>::infinity();
  cv::Point2d best_offset(0.0, 0.0);
  constexpr int kPatchRadius = 4;
  for (int y_shift = -2; y_shift <= 2; ++y_shift) {
    for (int x_shift = -2; x_shift <= 2; ++x_shift) {
      const cv::Point2d offset =
          static_cast<double>(x_shift) * x_step +
          static_cast<double>(y_shift) * y_step;
      std::vector<double> values;
      values.reserve(projected_points.size());
      for (const cv::Point2f& point : projected_points) {
        const double value = MeanPatchValue(
            blackhat, cv::Point2f(static_cast<float>(point.x + offset.x),
                                  static_cast<float>(point.y + offset.y)),
            kPatchRadius);
        if (std::isfinite(value)) {
          values.push_back(value);
        }
      }
      if (values.size() < 120U) {
        continue;
      }
      std::sort(values.begin(), values.end());
      const double mean =
          std::accumulate(values.begin(), values.end(), 0.0) /
          static_cast<double>(values.size());
      const double lower_quantile =
          values[static_cast<std::size_t>(0.2 * (values.size() - 1))];
      const double rank = mean + 0.5 * lower_quantile;
      if (rank > best_rank) {
        best_rank = rank;
        best_offset = offset;
      }
    }
  }
  return best_offset;
}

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

TrayGridResult BuildModelFitResult(
    const cv::Mat& bgr,
    const std::vector<cv::RotatedRect>& candidates,
    const TrayGridOptions& options,
    const cv::Mat& candidate_mask) {
  TrayGridResult result;
  result.candidate_mask = candidate_mask.clone();
  result.candidate_count = static_cast<int>(candidates.size());
  result.status = "INCOMPLETE_GRID";
  const int expected_count =
      options.expected_columns * options.expected_rows;
  if (candidates.size() < 40U) {
    return result;
  }
  const std::vector<cv::RotatedRect> tray_window_candidates =
      SelectTrayLikeCandidateWindow(bgr.size(), candidates, options);
  std::vector<cv::RotatedRect> model_candidates =
      ExtractHoughTrayCircles(bgr, tray_window_candidates, options);
  if (model_candidates.size() < 100U) {
    model_candidates = MergeNearbyCandidates(tray_window_candidates);
  }

  std::vector<double> xs;
  std::vector<double> ys;
  xs.reserve(model_candidates.size());
  ys.reserve(model_candidates.size());
  for (const cv::RotatedRect& candidate : model_candidates) {
    xs.push_back(candidate.center.x);
    ys.push_back(candidate.center.y);
  }
  const AxisFit x_fit =
      FitRegularAxis(xs, options.expected_columns, options);
  const AxisFit y_fit =
      FitRegularAxis(ys, options.expected_rows, options);
  if (!x_fit.ok || !y_fit.ok || x_fit.occupied < 8 ||
      y_fit.occupied < 10) {
    std::ostringstream status;
    status << "MODEL_AXIS_SUPPORT_LOW:x=" << x_fit.occupied
           << ",y=" << y_fit.occupied
           << ",n=" << model_candidates.size();
    result.status = status.str();
    return result;
  }

  const auto shifted_positions = [](const AxisFit& fit, int shift) {
    std::vector<double> positions = fit.positions;
    for (double& position : positions) {
      position += static_cast<double>(shift) * fit.spacing;
    }
    return positions;
  };
  const auto support_count = [&model_candidates](
                                 const std::vector<double>& x_positions,
                                 const std::vector<double>& y_positions) {
    constexpr double kAxisTolerance = 8.0;
    constexpr double kCombinedTolerance = 10.0;
    std::set<std::pair<int, int>> occupied_cells;
    for (const cv::RotatedRect& candidate : model_candidates) {
      double dx = 0.0;
      double dy = 0.0;
      const int column = NearestIndex(x_positions, candidate.center.x, &dx);
      const int row = NearestIndex(y_positions, candidate.center.y, &dy);
      if (column < 0 || row < 0 || dx > kAxisTolerance ||
          dy > kAxisTolerance || std::hypot(dx, dy) > kCombinedTolerance) {
        continue;
      }
      occupied_cells.emplace(column, row);
    }
    return static_cast<int>(occupied_cells.size());
  };
  std::vector<double> x_positions = x_fit.positions;
  std::vector<double> y_positions = y_fit.positions;
  int best_support = -1;
  for (int x_shift = -1; x_shift <= 1; ++x_shift) {
    const std::vector<double> shifted_x =
        shifted_positions(x_fit, x_shift);
    for (int y_shift = -1; y_shift <= 1; ++y_shift) {
      const std::vector<double> shifted_y =
          shifted_positions(y_fit, y_shift);
      const int support = support_count(shifted_x, shifted_y);
      if (support > best_support) {
        best_support = support;
        x_positions = shifted_x;
        y_positions = shifted_y;
      }
    }
  }

  struct AssignedCandidate {
    bool assigned = false;
    cv::Point2f center;
    cv::RotatedRect ellipse;
    double axis_distance = 0.0;
  };
  std::vector<AssignedCandidate> assigned(
      static_cast<std::size_t>(expected_count));
  constexpr double kAxisTolerance = 8.0;
  constexpr double kCombinedTolerance = 10.0;
  for (const cv::RotatedRect& candidate : model_candidates) {
    double dx = 0.0;
    double dy = 0.0;
    const int column = NearestIndex(x_positions, candidate.center.x, &dx);
    const int row = NearestIndex(y_positions, candidate.center.y, &dy);
    if (column < 0 || row < 0 || dx > kAxisTolerance ||
        dy > kAxisTolerance) {
      continue;
    }
    const double distance = std::hypot(dx, dy);
    if (distance > kCombinedTolerance) {
      continue;
    }
    const std::size_t index = static_cast<std::size_t>(
        row * options.expected_columns + column);
    if (!assigned[index].assigned ||
        distance < assigned[index].axis_distance) {
      assigned[index].assigned = true;
      assigned[index].center = candidate.center;
      assigned[index].ellipse = candidate;
      assigned[index].axis_distance = distance;
    }
  }

  std::vector<cv::Point2f> lattice_coordinates;
  std::vector<cv::Point2f> observed_centers;
  lattice_coordinates.reserve(static_cast<std::size_t>(expected_count));
  observed_centers.reserve(static_cast<std::size_t>(expected_count));
  int assigned_count = 0;
  std::vector<int> occupied_columns(
      static_cast<std::size_t>(options.expected_columns), 0);
  std::vector<int> occupied_rows(
      static_cast<std::size_t>(options.expected_rows), 0);
  const bool columns_increase_right = x_positions.back() > x_positions.front();
  const bool rows_increase_down = y_positions.back() > y_positions.front();
  for (int row = 0; row < options.expected_rows; ++row) {
    for (int column = 0; column < options.expected_columns; ++column) {
      const std::size_t index = static_cast<std::size_t>(
          row * options.expected_columns + column);
      if (!assigned[index].assigned) {
        continue;
      }
      const int grid_x = columns_increase_right
                             ? options.expected_columns - 1 - column
                             : column;
      const int grid_y = rows_increase_down
                             ? options.expected_rows - 1 - row
                             : row;
      lattice_coordinates.emplace_back(static_cast<float>(grid_x),
                                       static_cast<float>(grid_y));
      observed_centers.push_back(assigned[index].center);
      occupied_columns[static_cast<std::size_t>(column)] = 1;
      occupied_rows[static_cast<std::size_t>(row)] = 1;
      ++assigned_count;
    }
  }
  const int column_support =
      std::accumulate(occupied_columns.begin(), occupied_columns.end(), 0);
  const int row_support =
      std::accumulate(occupied_rows.begin(), occupied_rows.end(), 0);
  if (assigned_count < std::min(expected_count - 1, 49) ||
      column_support < 8 || row_support < 10) {
    std::ostringstream status;
    status << "MODEL_CELL_SUPPORT_LOW:cells=" << assigned_count
           << ",cols=" << column_support << ",rows=" << row_support
           << ",n=" << model_candidates.size();
    result.status = status.str();
    return result;
  }

  cv::Mat inlier_mask;
  cv::Mat homography = cv::findHomography(
      lattice_coordinates, observed_centers, cv::RANSAC,
      std::max(3.0, options.max_grid_residual_px), inlier_mask);
  if (homography.empty()) {
    result.status = "NO_GRID";
    return result;
  }

  std::vector<cv::Point2f> projected_observed;
  cv::perspectiveTransform(lattice_coordinates, projected_observed,
                           homography);
  int inlier_count = 0;
  double max_inlier_residual = 0.0;
  for (std::size_t i = 0; i < projected_observed.size(); ++i) {
    const bool inlier =
        inlier_mask.empty() ||
        inlier_mask.at<uchar>(static_cast<int>(i), 0) != 0U;
    if (!inlier) {
      continue;
    }
    ++inlier_count;
    max_inlier_residual =
        std::max(max_inlier_residual,
                 static_cast<double>(
                     cv::norm(projected_observed[i] - observed_centers[i])));
  }
  const double accepted_residual_limit =
      std::max(3.0, options.max_grid_residual_px);
  if (inlier_count < std::min(expected_count - 1, 25) ||
      max_inlier_residual > accepted_residual_limit) {
    std::ostringstream status;
    status << "GRID_RESIDUAL_TOO_LARGE:inliers=" << inlier_count
           << ",max=" << max_inlier_residual
           << ",cells=" << assigned_count
           << ",n=" << model_candidates.size();
    result.status = status.str();
    return result;
  }

  std::vector<cv::Point2f> all_lattice_coordinates;
  all_lattice_coordinates.reserve(static_cast<std::size_t>(expected_count));
  for (int row = 0; row < options.expected_rows; ++row) {
    for (int column = 0; column < options.expected_columns; ++column) {
      const int grid_x = columns_increase_right
                             ? options.expected_columns - 1 - column
                             : column;
      const int grid_y = rows_increase_down
                             ? options.expected_rows - 1 - row
                             : row;
      all_lattice_coordinates.emplace_back(static_cast<float>(grid_x),
                                           static_cast<float>(grid_y));
    }
  }
  std::vector<cv::Point2f> all_projected;
  cv::perspectiveTransform(all_lattice_coordinates, all_projected,
                           homography);
  const cv::Point2d integer_offset =
      OptimizeIntegerGridOffsetByHoleResponse(bgr, homography, all_projected);
  if (std::abs(integer_offset.x) > 1e-6 ||
      std::abs(integer_offset.y) > 1e-6) {
    for (cv::Point2f& point : all_projected) {
      point.x += static_cast<float>(integer_offset.x);
      point.y += static_cast<float>(integer_offset.y);
    }
    cv::Mat translation =
        (cv::Mat_<double>(3, 3) << 1.0, 0.0, integer_offset.x,
         0.0, 1.0, integer_offset.y,
         0.0, 0.0, 1.0);
    homography = translation * homography;
  }

  cv::Mat tray_body_mask;
  if (!BuildTrayBodyMask(bgr, &tray_body_mask)) {
    result.status = "TRAY_BODY_MASK_FAILED";
    return result;
  }
  const int tray_body_inside_count =
      CountPointsInsideMask(all_projected, tray_body_mask);
  if (tray_body_inside_count < 132) {
    std::ostringstream status;
    status << "TRAY_BODY_CONSISTENCY_FAILED:inside="
           << tray_body_inside_count << "/140";
    result.status = status.str();
    return result;
  }

  result.points.reserve(static_cast<std::size_t>(expected_count));
  result.candidate_mask = cv::Mat::zeros(bgr.size(), CV_8UC1);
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
      point.center = all_projected[index];
      if (assigned[index].assigned) {
        point.ellipse = assigned[index].ellipse;
        const cv::Point2f observed = assigned[index].center;
        point.fit_residual_px = cv::norm(all_projected[index] - observed);
        if (point.fit_residual_px <= accepted_residual_limit) {
          result.max_grid_residual_px =
              std::max(result.max_grid_residual_px, point.fit_residual_px);
        }
      } else {
        const cv::Size2f size(
            static_cast<float>(2.0 * options.radial_max_radius_px),
            static_cast<float>(2.0 * options.radial_max_radius_px));
        point.ellipse = cv::RotatedRect(all_projected[index], size, 0.0F);
      }
      result.points.push_back(point);
      cv::ellipse(result.candidate_mask, point.ellipse, cv::Scalar::all(255),
                  cv::FILLED, cv::LINE_8);

      if (column + 1 < options.expected_columns) {
        x_spacing_sum += cv::norm(all_projected[index + 1] -
                                  all_projected[index]);
        ++x_spacing_count;
      }
      if (row + 1 < options.expected_rows) {
        y_spacing_sum += cv::norm(
            all_projected[index + options.expected_columns] -
            all_projected[index]);
        ++y_spacing_count;
      }
    }
  }
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      result.grid_to_pixel(row, column) =
          homography.at<double>(row, column);
    }
  }
  result.columns = options.expected_columns;
  result.rows = options.expected_rows;
  result.grid_candidate_count = assigned_count;
  result.row_candidate_count = row_support;
  result.selected_row_count = options.expected_rows;
  result.mean_x_spacing_px =
      x_spacing_sum / static_cast<double>(x_spacing_count);
  result.mean_y_spacing_px =
      y_spacing_sum / static_cast<double>(y_spacing_count);
  result.max_grid_residual_px =
      std::max(result.max_grid_residual_px, max_inlier_residual);
  result.ok = true;
  result.status = "OK_MODEL_FIT";
  return result;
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
    TrayGridResult model_fit =
        BuildModelFitResult(bgr, candidates, options, result.candidate_mask);
    model_fit.candidate_count = result.candidate_count;
    model_fit.row_candidate_count =
        std::max(model_fit.row_candidate_count, result.row_candidate_count);
    return model_fit;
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

TrayGridResult BuildTrayGridFromCorners(const cv::Point2f& tl,
                                        const cv::Point2f& tr,
                                        const cv::Point2f& bl,
                                        const cv::Point2f& br,
                                        int columns,
                                        int rows,
                                        std::string* error) {
  TrayGridResult result;
  if (columns <= 1 || rows <= 1) {
    if (error != nullptr) {
      *error = "invalid grid size";
    }
    result.status = "INVALID_GRID_SIZE";
    return result;
  }
  const auto finite = [](const cv::Point2f& p) {
    return std::isfinite(p.x) && std::isfinite(p.y);
  };
  if (!finite(tl) || !finite(tr) || !finite(bl) || !finite(br)) {
    if (error != nullptr) {
      *error = "corner point is not finite";
    }
    result.status = "INVALID_CORNER";
    return result;
  }

  // Four corners -> homography (grid coordinate -> pixel).
  // Grid convention matches DetectTrayGrid: grid_x=0 is the rightmost column,
  // grid_x=columns-1 the leftmost; grid_y=0 the bottommost row, grid_y=rows-1
  // the topmost.  Hence the pixel corners map as:
  //   TL(top-left)     -> (columns-1, rows-1)
  //   TR(top-right)    -> (0, rows-1)
  //   BL(bottom-left)  -> (columns-1, 0)
  //   BR(bottom-right) -> (0, 0)
  const std::vector<cv::Point2f> grid_corners = {
      cv::Point2f(static_cast<float>(columns - 1),
                  static_cast<float>(rows - 1)),
      cv::Point2f(0.0f, static_cast<float>(rows - 1)),
      cv::Point2f(static_cast<float>(columns - 1), 0.0f),
      cv::Point2f(0.0f, 0.0f)};
  const std::vector<cv::Point2f> pixel_corners = {tl, tr, bl, br};
  const cv::Mat homography =
      cv::findHomography(grid_corners, pixel_corners, 0);
  if (homography.empty()) {
    if (error != nullptr) {
      *error = "failed to fit homography from four corners";
    }
    result.status = "NO_GRID";
    return result;
  }

  result.columns = columns;
  result.rows = rows;
  result.grid_to_pixel = cv::Matx33d(
      homography.at<double>(0, 0), homography.at<double>(0, 1),
      homography.at<double>(0, 2), homography.at<double>(1, 0),
      homography.at<double>(1, 1), homography.at<double>(1, 2),
      homography.at<double>(2, 0), homography.at<double>(2, 1),
      homography.at<double>(2, 2));
  result.points.reserve(static_cast<std::size_t>(columns) *
                        static_cast<std::size_t>(rows));
  for (int row = 0; row < rows; ++row) {
    for (int column = 0; column < columns; ++column) {
      TrayGridPoint point;
      point.grid_x = column;
      point.grid_y = row;
      point.center = ProjectGridPoint(homography,
                                      static_cast<double>(column),
                                      static_cast<double>(row));
      point.fit_residual_px = 0.0;
      result.points.push_back(point);
    }
  }
  // Mean spacing derived from the four corners (the grid is a homography of a
  // regular lattice, so the corner span over (N-1) gaps is the clean estimate).
  result.mean_x_spacing_px =
      (cv::norm(tr - tl) / static_cast<double>(columns - 1) +
       cv::norm(br - bl) / static_cast<double>(columns - 1)) /
      2.0;
  result.mean_y_spacing_px =
      (cv::norm(bl - tl) / static_cast<double>(rows - 1) +
       cv::norm(br - tr) / static_cast<double>(rows - 1)) /
      2.0;
  result.grid_candidate_count = static_cast<int>(result.points.size());
  result.candidate_count = static_cast<int>(result.points.size());
  result.max_grid_residual_px = 0.0;
  result.ok = true;
  result.status = "OK_MANUAL_CORNERS";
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
