#include "letbe/asymmetric_circle_grid.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <chrono>

namespace letbe {
namespace robotics_calibration {

std::vector<cv::Point3f> BuildAsymmetricGridObjectPoints(int cols, int rows,
                                                         double spacing_mm) {
  std::vector<cv::Point3f> points;
  points.reserve(static_cast<size_t>(cols) * static_cast<size_t>(rows));
  for (int row = 0; row < rows; ++row) {
    for (int col = 0; col < cols; ++col) {
      const double x = (2.0 * col + (row % 2)) * spacing_mm;
      const double y = row * spacing_mm;
      points.emplace_back(static_cast<float>(x), static_cast<float>(y), 0.0f);
    }
  }
  return points;
}

namespace {

cv::Ptr<cv::SimpleBlobDetector> MakeBlobDetector(
    const AsymmetricCircleGridOptions& options) {
  cv::SimpleBlobDetector::Params params;
  // The board is black with WHITE circles, so we detect bright blobs.
  params.blobColor = 255;
  params.minThreshold = 50;
  params.maxThreshold = 255;
  params.thresholdStep = 10;
  params.filterByArea = true;
  params.minArea = static_cast<float>(options.blob_min_area);
  params.maxArea = static_cast<float>(options.blob_max_area);
  params.filterByCircularity = true;
  params.minCircularity = static_cast<float>(options.blob_circularity_min);
  params.filterByConvexity = true;
  params.minConvexity = static_cast<float>(options.blob_convexity_min);
  params.filterByInertia = true;
  params.maxInertiaRatio = static_cast<float>(options.blob_inertia_max);
  return cv::SimpleBlobDetector::create(params);
}

}  // namespace

AsymmetricCircleGridResult DetectAsymmetricCircleGrid(
    const cv::Mat& image, const AsymmetricCircleGridOptions& options) {
  AsymmetricCircleGridResult result;
  result.expected_points = options.cols * options.rows;
  if (image.empty()) {
    result.status = "EMPTY_IMAGE";
    return result;
  }
  if (options.cols < 2 || options.rows < 2) {
    result.status = "INVALID_PATTERN_SIZE";
    return result;
  }

  cv::Mat gray;
  if (image.channels() == 3) {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  } else if (image.channels() == 1) {
    gray = image;
  } else {
    result.status = "UNSUPPORTED_CHANNELS";
    return result;
  }

  const auto start = std::chrono::steady_clock::now();
  const cv::Size pattern(options.cols, options.rows);
  std::vector<cv::Point2f> centers;
  const bool found = cv::findCirclesGrid(
      gray, pattern, centers, cv::CALIB_CB_ASYMMETRIC_GRID,
      MakeBlobDetector(options));
  result.detection_ms =
      std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - start)
          .count();

  if (!found) {
    result.status = "GRID_NOT_FOUND";
    return result;
  }
  const int detected = static_cast<int>(centers.size());
  if (detected != result.expected_points) {
    result.status = "POINT_COUNT_MISMATCH:" + std::to_string(detected);
    return result;
  }

  result.image_points = centers;
  result.has_metric_scale = options.spacing_mm > 0.0;
  if (result.has_metric_scale) {
    result.object_points = BuildAsymmetricGridObjectPoints(
        options.cols, options.rows, options.spacing_mm);
  }
  result.ok = true;
  result.status = "OK";
  return result;
}

cv::Mat DrawCircleGridDebug(const cv::Mat& image,
                            const std::vector<cv::Point2f>& image_points,
                            bool draw_ids) {
  cv::Mat debug;
  if (image.channels() == 3) {
    debug = image.clone();
  } else if (image.channels() == 1) {
    cv::cvtColor(image, debug, cv::COLOR_GRAY2BGR);
  } else {
    debug = cv::Mat::zeros(image.size(), CV_8UC3);
  }
  for (size_t i = 0; i < image_points.size(); ++i) {
    const cv::Point2f& p = image_points[i];
    const cv::Point center(cvRound(p.x), cvRound(p.y));
    cv::circle(debug, center, 4, cv::Scalar(0, 0, 255), -1, cv::LINE_AA);
    cv::circle(debug, center, 6, cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
    if (draw_ids) {
      cv::putText(debug, std::to_string(i), center + cv::Point(8, -8),
                  cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 255, 255), 1,
                  cv::LINE_AA);
    }
  }
  return debug;
}

}  // namespace robotics_calibration
}  // namespace letbe
