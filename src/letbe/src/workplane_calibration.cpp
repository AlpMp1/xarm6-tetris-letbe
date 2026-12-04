#include "letbe/workplane_calibration.h"

#include <cmath>

namespace letbe {
namespace robotics_calibration {

WorkPlaneResult FitPlaneFromPoints(const std::vector<cv::Mat>& base_points) {
  WorkPlaneResult result;
  result.sample_count = static_cast<int>(base_points.size());
  if (base_points.size() < 3) {
    result.status = "INSUFFICIENT_POINTS";
    return result;
  }

  const int n = static_cast<int>(base_points.size());
  // Centroid.
  cv::Mat centroid = cv::Mat::zeros(3, 1, CV_64F);
  for (const cv::Mat& p : base_points) {
    centroid += p;
  }
  centroid /= n;

  // Covariance.
  cv::Mat cov = cv::Mat::zeros(3, 3, CV_64F);
  for (const cv::Mat& p : base_points) {
    const cv::Mat d = p - centroid;
    cov += d * d.t();
  }

  cv::Mat eigenvalues;
  cv::Mat eigenvectors;
  cv::eigen(cov, eigenvalues, eigenvectors);

  // Normal is the eigenvector with the smallest eigenvalue.  OpenCV returns
  // eigenvectors as rows, sorted by descending eigenvalue by default is not
  // guaranteed, so select the row with the smallest eigenvalue explicitly.
  int min_index = 0;
  double min_value = eigenvalues.at<double>(0, 0);
  for (int i = 1; i < eigenvalues.rows; ++i) {
    const double value = eigenvalues.at<double>(i, 0);
    if (value < min_value) {
      min_value = value;
      min_index = i;
    }
  }
  cv::Mat normal = eigenvectors.row(min_index).t();
  // Ensure z-component points up so the plane has a consistent sign.
  if (normal.at<double>(2, 0) < 0.0) {
    normal = -normal;
  }
  const double d = -normal.dot(centroid);

  result.plane.normal = normal.clone();
  result.plane.d = d;

  // Residuals: | n . p + d |.
  double sum = 0.0;
  double max = 0.0;
  for (const cv::Mat& p : base_points) {
    const double residual =
        std::abs(normal.dot(p) + d);
    sum += residual;
    max = std::max(max, residual);
  }
  result.residual_mm = sum / n;
  result.max_residual_mm = max;
  result.ok = true;
  result.status = "OK";
  return result;
}

WorkPlaneResult PlaneFromBoard(const Pose& base_T_flange,
                               const Pose& flange_T_camera,
                               const Pose& camera_T_grid) {
  WorkPlaneResult result;
  const Pose base_T_camera = ComposePose(base_T_flange, flange_T_camera);
  const Pose base_T_grid = ComposePose(base_T_camera, camera_T_grid);

  // The grid z=0 plane's normal is the third column of the rotation; the
  // offset is the z-component of the translation.
  const cv::Mat rotation = RotationPart(base_T_grid);
  const cv::Mat translation = TranslationPart(base_T_grid);
  cv::Mat normal = rotation.col(2).clone();
  if (normal.at<double>(2, 0) < 0.0) {
    normal = -normal;
  }
  const double d = -normal.dot(translation);

  result.plane.normal = normal;
  result.plane.d = d;
  result.sample_count = 1;
  result.ok = true;
  result.status = "OK";
  return result;
}

}  // namespace robotics_calibration
}  // namespace letbe
