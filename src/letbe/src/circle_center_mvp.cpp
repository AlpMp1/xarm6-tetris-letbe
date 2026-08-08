#include "letbe/circle_center_mvp.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace letbe {
namespace calibration {
namespace {

struct Triplet {
  std::array<std::size_t, 3> indices{};
  double score = 0.0;
  double midpoint_error_px = 0.0;
};

double Median(std::vector<double> values) {
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const std::size_t middle = values.size() / 2;
  if (values.size() % 2 == 1) {
    return values[middle];
  }
  return 0.5 * (values[middle - 1] + values[middle]);
}

double MeanDiameter(const cv::RotatedRect& ellipse) {
  return 0.5 * (static_cast<double>(ellipse.size.width) +
                static_cast<double>(ellipse.size.height));
}

double PointLineDistance(const cv::Point2f& point,
                         const cv::Point2f& start,
                         const cv::Point2f& end) {
  const cv::Point2f line = end - start;
  const double length = cv::norm(line);
  if (length <= std::numeric_limits<double>::epsilon()) {
    return std::numeric_limits<double>::infinity();
  }
  const cv::Point2f offset = point - start;
  return std::abs(static_cast<double>(line.x) * offset.y -
                  static_cast<double>(line.y) * offset.x) /
         length;
}

std::array<std::size_t, 3> OrderTriplet(
    const std::array<std::size_t, 3>& indices,
    const std::vector<cv::RotatedRect>& candidates) {
  double longest = -1.0;
  int endpoint_a = 0;
  int endpoint_b = 1;
  for (int a = 0; a < 3; ++a) {
    for (int b = a + 1; b < 3; ++b) {
      const double distance =
          cv::norm(candidates[indices[static_cast<std::size_t>(a)]].center -
                   candidates[indices[static_cast<std::size_t>(b)]].center);
      if (distance > longest) {
        longest = distance;
        endpoint_a = a;
        endpoint_b = b;
      }
    }
  }

  int middle = 0;
  while (middle == endpoint_a || middle == endpoint_b) {
    ++middle;
  }
  return {indices[static_cast<std::size_t>(endpoint_a)],
          indices[static_cast<std::size_t>(middle)],
          indices[static_cast<std::size_t>(endpoint_b)]};
}

}  // namespace

CircleFrameResult DetectCircleCenter(const cv::Mat& bgr,
                                     const CircleMvpOptions& options) {
  CircleFrameResult result;
  if (bgr.empty() || bgr.type() != CV_8UC3) {
    result.status = "INVALID_IMAGE";
    return result;
  }

  cv::Mat gray;
  cv::Mat blurred;
  cv::Mat blackhat;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  cv::GaussianBlur(gray, blurred, cv::Size(3, 3), 0.0);
  const cv::Mat kernel =
      cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(21, 21));
  cv::morphologyEx(blurred, blackhat, cv::MORPH_BLACKHAT, kernel);
  cv::threshold(blackhat, result.mask, 0, 255,
                cv::THRESH_BINARY | cv::THRESH_OTSU);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(result.mask.clone(), contours, cv::RETR_EXTERNAL,
                   cv::CHAIN_APPROX_NONE);

  std::vector<cv::RotatedRect> candidates;
  for (const std::vector<cv::Point>& contour : contours) {
    const double area = std::abs(cv::contourArea(contour));
    if (area < options.min_area_px || area > options.max_area_px ||
        contour.size() < 5) {
      continue;
    }
    const cv::RotatedRect ellipse = cv::fitEllipse(contour);
    const double major =
        std::max<double>(ellipse.size.width, ellipse.size.height);
    const double minor =
        std::min<double>(ellipse.size.width, ellipse.size.height);
    if (major <= 0.0 || minor / major < options.min_axis_ratio) {
      continue;
    }
    if (ellipse.center.x - 0.5F * ellipse.size.width < 0.0F ||
        ellipse.center.y - 0.5F * ellipse.size.height < 0.0F ||
        ellipse.center.x + 0.5F * ellipse.size.width >= bgr.cols ||
        ellipse.center.y + 0.5F * ellipse.size.height >= bgr.rows) {
      continue;
    }
    candidates.push_back(ellipse);
  }

  if (candidates.size() < 3) {
    result.status = "NO_TRIPLET";
    return result;
  }

  std::vector<Triplet> valid;
  for (std::size_t i = 0; i + 2 < candidates.size(); ++i) {
    for (std::size_t j = i + 1; j + 1 < candidates.size(); ++j) {
      for (std::size_t k = j + 1; k < candidates.size(); ++k) {
        const std::array<std::size_t, 3> ordered =
            OrderTriplet({i, j, k}, candidates);
        const cv::Point2f& left = candidates[ordered[0]].center;
        const cv::Point2f& middle = candidates[ordered[1]].center;
        const cv::Point2f& right = candidates[ordered[2]].center;
        const double left_spacing = cv::norm(middle - left);
        const double right_spacing = cv::norm(right - middle);
        const double mean_spacing = 0.5 * (left_spacing + right_spacing);
        if (mean_spacing <= std::numeric_limits<double>::epsilon()) {
          continue;
        }

        const std::array<double, 3> diameters = {
            MeanDiameter(candidates[ordered[0]]),
            MeanDiameter(candidates[ordered[1]]),
            MeanDiameter(candidates[ordered[2]])};
        const auto minmax =
            std::minmax_element(diameters.begin(), diameters.end());
        const double mean_diameter =
            std::accumulate(diameters.begin(), diameters.end(), 0.0) / 3.0;
        const double size_error =
            (*minmax.second - *minmax.first) / mean_diameter;
        const double line_error =
            PointLineDistance(middle, left, right) / mean_spacing;
        const double spacing_error =
            std::abs(left_spacing - right_spacing) / mean_spacing;
        const cv::Point2f side_midpoint = 0.5F * (left + right);
        const double midpoint_error = cv::norm(middle - side_midpoint);

        if (size_error > options.max_size_error ||
            line_error > options.max_line_error ||
            spacing_error > options.max_spacing_error ||
            midpoint_error > options.max_midpoint_error_px) {
          continue;
        }
        valid.push_back(Triplet{
            ordered,
            size_error + line_error + spacing_error +
                midpoint_error / mean_spacing,
            midpoint_error});
      }
    }
  }

  if (valid.empty()) {
    result.status = "GEOMETRY_MISMATCH";
    return result;
  }
  std::sort(valid.begin(), valid.end(),
            [](const Triplet& a, const Triplet& b) {
              return a.score < b.score;
            });
  if (valid.size() > 1 && valid[1].score - valid[0].score <= 0.05) {
    result.status = "AMBIGUOUS_TRIPLET";
    return result;
  }

  for (std::size_t i = 0; i < 3; ++i) {
    result.holes[i] = candidates[valid[0].indices[i]];
  }
  result.mask = cv::Mat::zeros(bgr.size(), CV_8UC1);
  for (const cv::RotatedRect& hole : result.holes) {
    cv::ellipse(result.mask, hole, cv::Scalar::all(255), cv::FILLED,
                cv::LINE_8);
  }
  result.center = result.holes[1].center;
  result.midpoint_error_px = valid[0].midpoint_error_px;
  result.ok = true;
  result.status = "OK";
  return result;
}

CircleBatchResult FuseCircleCenters(
    const std::vector<CircleFrameResult>& frames,
    const CircleMvpOptions& options) {
  CircleBatchResult result;
  if (frames.size() != static_cast<std::size_t>(options.frame_count)) {
    result.status = "WRONG_FRAME_COUNT";
    return result;
  }

  std::vector<std::size_t> valid_indices;
  std::vector<double> xs;
  std::vector<double> ys;
  for (std::size_t i = 0; i < frames.size(); ++i) {
    if (!frames[i].ok ||
        frames[i].midpoint_error_px > options.max_midpoint_error_px) {
      continue;
    }
    valid_indices.push_back(i);
    xs.push_back(frames[i].center.x);
    ys.push_back(frames[i].center.y);
  }
  if (valid_indices.size() <
      static_cast<std::size_t>(options.min_valid_frames)) {
    result.status = "INSUFFICIENT_VALID_FRAMES";
    return result;
  }

  const cv::Point2d anchor(Median(xs), Median(ys));
  std::vector<std::size_t> inliers;
  std::vector<double> anchor_distances;
  for (const std::size_t index : valid_indices) {
    const double distance = cv::norm(frames[index].center - anchor);
    if (distance <= options.outlier_distance_px) {
      inliers.push_back(index);
      anchor_distances.push_back(distance);
    }
  }
  if (inliers.size() < static_cast<std::size_t>(options.min_valid_frames)) {
    result.status = "INSUFFICIENT_VALID_FRAMES";
    return result;
  }

  cv::Point2d sum(0.0, 0.0);
  for (const std::size_t index : inliers) {
    sum += frames[index].center;
  }
  result.center =
      sum * (1.0 / static_cast<double>(inliers.size()));
  result.center_mad_px = Median(anchor_distances);
  result.valid_frames = static_cast<int>(inliers.size());

  double nearest = std::numeric_limits<double>::infinity();
  for (const std::size_t index : inliers) {
    const double distance = cv::norm(frames[index].center - result.center);
    result.center_max_error_px =
        std::max(result.center_max_error_px, distance);
    if (distance < nearest) {
      nearest = distance;
      result.representative_index = index;
    }
  }
  if (result.center_mad_px > options.max_center_mad_px) {
    result.status = "CENTER_JITTER_TOO_LARGE";
    return result;
  }

  result.ok = true;
  result.status = "OK";
  return result;
}

cv::Mat DrawCircleCenterResult(const cv::Mat& bgr,
                               const CircleFrameResult& frame,
                               const CircleBatchResult& batch) {
  cv::Mat output = bgr.clone();
  if (!frame.ok || !batch.ok) {
    return output;
  }
  for (const cv::RotatedRect& hole : frame.holes) {
    cv::ellipse(output, hole, cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
  }
  constexpr int kPointShift = 4;
  constexpr int kPointScale = 1 << kPointShift;
  cv::circle(output,
             cv::Point(cvRound(batch.center.x * kPointScale),
                       cvRound(batch.center.y * kPointScale)),
             kPointScale, cv::Scalar(0, 0, 255), cv::FILLED, cv::LINE_AA,
             kPointShift);
  return output;
}

}  // namespace calibration
}  // namespace letbe
