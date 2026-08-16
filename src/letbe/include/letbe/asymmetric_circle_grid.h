#pragma once

// 4x7 asymmetric circle-grid detector.
//
// The board is a black plate with white circles arranged in a 4-column x
// 7-row asymmetric grid (CALIB_CB_ASYMMETRIC_GRID).  OpenCV's
// cv::findCirclesGrid detects the centres and orders them; this module adds:
//   - metric object points (in millimetres) when spacing_mm is known
//   - a numbered debug image
//   - structured error reporting instead of a bare boolean
//
// The object-point layout follows the standard asymmetric formula:
//   for row in 0..rows-1:
//     for col in 0..cols-1:
//       x = (2*col + row % 2) * spacing_mm
//       y = row * spacing_mm
//       z = 0
// Detection alone does not need spacing_mm; the PnP / hand-eye stages do.

#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace letbe {
namespace robotics_calibration {

struct AsymmetricCircleGridOptions {
  int cols = 4;
  int rows = 7;
  // Physical spacing between neighbouring circle centres, in millimetres.
  // 0.0 means "unknown": detection still works but object points are unitless
  // and must not be used for metric PnP / hand-eye.
  double spacing_mm = 0.0;

  // Blob-detector tuning.  These are loose defaults suitable for a clean
  // black board under normal illumination; they are exposed so the operator
  // can adapt without recompiling.
  double blob_min_area = 20.0;       // px^2
  double blob_max_area = 4000.0;     // px^2
  double blob_circularity_min = 0.7; // 0..1, 1 = perfect circle
  double blob_convexity_min = 0.8;   // 0..1
  double blob_inertia_max = 1.0;     // 0..1, higher = allow round blobs
};

struct AsymmetricCircleGridResult {
  bool ok = false;
  // Detected centres in image space, ordered by findCirclesGrid.
  std::vector<cv::Point2f> image_points;
  // Metric 3D points (in mm) corresponding 1:1 to image_points.  Empty when
  // spacing_mm <= 0.
  std::vector<cv::Point3f> object_points;
  bool has_metric_scale = false;
  int expected_points = 0;
  std::string status;
  double detection_ms = 0.0;
};

// Detect an asymmetric circle grid in a BGR or grayscale image.
AsymmetricCircleGridResult DetectAsymmetricCircleGrid(
    const cv::Mat& image, const AsymmetricCircleGridOptions& options);

// Build metric object points for a cols x rows asymmetric grid.
std::vector<cv::Point3f> BuildAsymmetricGridObjectPoints(int cols, int rows,
                                                         double spacing_mm);

// Draw the detected circle centres with their 0-based indices onto a copy of
// the input image (BGR).  Used for the debug image and report.
cv::Mat DrawCircleGridDebug(const cv::Mat& image,
                            const std::vector<cv::Point2f>& image_points,
                            bool draw_ids);

}  // namespace robotics_calibration
}  // namespace letbe
