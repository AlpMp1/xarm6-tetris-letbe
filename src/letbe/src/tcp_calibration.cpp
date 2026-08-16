#include "letbe/tcp_calibration.h"

#include <cmath>
#include <random>

namespace letbe {
namespace robotics_calibration {

TcpCalibrationResult SolveTcpCalibration(
    const std::vector<Pose>& base_T_flange) {
  TcpCalibrationResult result;
  result.sample_count = static_cast<int>(base_T_flange.size());
  if (base_T_flange.size() < 4) {
    result.status = "INSUFFICIENT_SAMPLES";
    return result;
  }

  const int n = static_cast<int>(base_T_flange.size());
  // Unknowns: F_p_T (3) + B_p_fixed (3) = 6.
  // Each sample contributes 3 equations: R_i * F_p_T - B_p_fixed = -t_i.
  cv::Mat A = cv::Mat::zeros(3 * n, 6, CV_64F);
  cv::Mat b = cv::Mat::zeros(3 * n, 1, CV_64F);
  for (int i = 0; i < n; ++i) {
    const cv::Mat R = RotationPart(base_T_flange[i]);
    const cv::Mat t = TranslationPart(base_T_flange[i]);
    cv::Mat row_block = A(cv::Rect(0, 3 * i, 6, 3));
    R.copyTo(row_block(cv::Rect(0, 0, 3, 3)));
    cv::Mat identity = cv::Mat::eye(3, 3, CV_64F);
    cv::Mat minus_i = -identity;
    minus_i.copyTo(row_block(cv::Rect(3, 0, 3, 3)));
    cv::Mat neg_t = -t;
    neg_t.copyTo(b(cv::Rect(0, 3 * i, 1, 3)));
  }

  cv::Mat solution;
  const bool solved = cv::solve(A, b, solution, cv::DECOMP_SVD);
  if (!solved) {
    result.status = "SVD_FAILED";
    return result;
  }

  result.flange_p_tcp = solution(cv::Rect(0, 0, 1, 3)).clone();
  result.base_p_fixed = solution(cv::Rect(0, 3, 1, 3)).clone();

  // Residual: mean and max over all samples of || R_i * F_p_T + t_i - p_fixed ||.
  double sum = 0.0;
  double max = 0.0;
  for (int i = 0; i < n; ++i) {
    const cv::Mat R = RotationPart(base_T_flange[i]);
    const cv::Mat t = TranslationPart(base_T_flange[i]);
    const cv::Mat predicted = R * result.flange_p_tcp + t;
    const double residual = cv::norm(predicted - result.base_p_fixed);
    sum += residual;
    max = std::max(max, residual);
  }
  result.residual_mm = sum / n;
  result.max_residual_mm = max;
  result.ok = true;
  result.status = "OK";
  return result;
}

std::vector<Pose> GenerateSyntheticTcpPoses(const cv::Mat& flange_p_tcp,
                                            const cv::Mat& base_p_fixed,
                                            int sample_count) {
  std::vector<Pose> poses;
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> angle(-0.5, 0.5);

  for (int i = 0; i < sample_count; ++i) {
    const cv::Mat R = RotationFromRpy(angle(rng), angle(rng), angle(rng));
    // Invert the constraint: B_t_F = B_p_fixed - R * F_p_T.
    const cv::Mat t = base_p_fixed - R * flange_p_tcp;
    poses.push_back(PoseFromRotationTranslation(R, t));
  }
  return poses;
}

}  // namespace robotics_calibration
}  // namespace letbe
