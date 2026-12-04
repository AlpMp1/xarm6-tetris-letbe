#include "letbe/pixel_to_base_projector.h"

#include <cmath>

namespace letbe {
namespace robotics_calibration {

PixelToBaseResult ProjectPixelToBase(const cv::Point2d& pixel,
                                     const CameraIntrinsics& intrinsics,
                                     const Pose& base_T_flange,
                                     const Pose& flange_T_camera,
                                     const WorkPlane& plane) {
  PixelToBaseResult result;
  if (intrinsics.K.rows != 3 || intrinsics.K.cols != 3) {
    result.status = "INVALID_K";
    return result;
  }

  const cv::Mat K_inv = intrinsics.K.inv();
  const cv::Mat pixel_h = (cv::Mat_<double>(3, 1) << pixel.x, pixel.y, 1.0);
  const cv::Mat ray_c = K_inv * pixel_h;

  const Pose base_T_camera = ComposePose(base_T_flange, flange_T_camera);
  const cv::Mat R_bc = RotationPart(base_T_camera);
  const cv::Mat t_bc = TranslationPart(base_T_camera);

  const cv::Mat ray_b_origin = t_bc;
  const cv::Mat ray_b_dir = R_bc * ray_c;

  // Intersect with plane n . X + d = 0.
  const cv::Mat n = plane.normal;
  const double denominator = n.dot(ray_b_dir);
  if (std::abs(denominator) < 1e-12) {
    result.status = "RAY_PARALLEL_TO_PLANE";
    return result;
  }
  const double lambda = -(n.dot(ray_b_origin) + plane.d) / denominator;
  if (lambda < 0.0) {
    result.status = "INTERSECTION_BEHIND_CAMERA";
    return result;
  }

  result.base_point = ray_b_origin + lambda * ray_b_dir;
  result.ok = true;
  result.status = "OK";
  return result;
}

}  // namespace robotics_calibration
}  // namespace letbe
