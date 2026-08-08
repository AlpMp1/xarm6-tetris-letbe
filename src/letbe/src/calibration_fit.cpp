#include "letbe/calibration_fit.h"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

namespace letbe {
namespace calibration {
namespace {

bool IsFinitePair(const PlanarPair& pair) {
  return std::isfinite(pair.source.x) && std::isfinite(pair.source.y) &&
         std::isfinite(pair.target.x) && std::isfinite(pair.target.y);
}

std::vector<PlanarPair> ValidPairsOnly(const std::vector<PlanarPair>& pairs) {
  std::vector<PlanarPair> valid;
  valid.reserve(pairs.size());
  for (const PlanarPair& pair : pairs) {
    if (IsFinitePair(pair)) {
      valid.push_back(pair);
    }
  }
  return valid;
}

bool FitAffineMatrix(const std::vector<PlanarPair>& pairs,
                     cv::Mat* matrix,
                     std::string* error) {
  if (matrix == nullptr) {
    return false;
  }

  cv::Mat a = cv::Mat::zeros(static_cast<int>(pairs.size() * 2), 6, CV_64F);
  cv::Mat b = cv::Mat::zeros(static_cast<int>(pairs.size() * 2), 1, CV_64F);
  for (std::size_t i = 0; i < pairs.size(); ++i) {
    const int row = static_cast<int>(i * 2);
    const PlanarPair& pair = pairs[i];
    a.at<double>(row, 0) = pair.source.x;
    a.at<double>(row, 1) = pair.source.y;
    a.at<double>(row, 2) = 1.0;
    b.at<double>(row, 0) = pair.target.x;

    a.at<double>(row + 1, 3) = pair.source.x;
    a.at<double>(row + 1, 4) = pair.source.y;
    a.at<double>(row + 1, 5) = 1.0;
    b.at<double>(row + 1, 0) = pair.target.y;
  }

  cv::Mat solution;
  if (!cv::solve(a, b, solution, cv::DECOMP_SVD)) {
    if (error != nullptr) {
      *error = "OpenCV solve failed for affine model";
    }
    return false;
  }

  *matrix = (cv::Mat_<double>(2, 3) << solution.at<double>(0, 0),
              solution.at<double>(1, 0), solution.at<double>(2, 0),
              solution.at<double>(3, 0), solution.at<double>(4, 0),
              solution.at<double>(5, 0));
  return true;
}

bool FitHomographyMatrix(const std::vector<PlanarPair>& pairs,
                         cv::Mat* matrix,
                         std::string* error) {
  if (matrix == nullptr) {
    return false;
  }

  std::vector<cv::Point2d> sources;
  std::vector<cv::Point2d> targets;
  sources.reserve(pairs.size());
  targets.reserve(pairs.size());
  for (const PlanarPair& pair : pairs) {
    sources.push_back(pair.source);
    targets.push_back(pair.target);
  }

  cv::Mat fitted = cv::findHomography(sources, targets, 0);
  if (fitted.empty()) {
    if (error != nullptr) {
      *error = "OpenCV fit failed for homography model";
    }
    return false;
  }
  fitted.convertTo(*matrix, CV_64F);
  return true;
}

bool FitMatrix(PlanarModel model,
               const std::vector<PlanarPair>& input_pairs,
               cv::Mat* matrix,
               std::string* error) {
  const std::vector<PlanarPair> pairs = ValidPairsOnly(input_pairs);
  if (static_cast<int>(pairs.size()) < MinPointCount(model)) {
    if (error != nullptr) {
      std::ostringstream oss;
      oss << PlanarModelName(model) << " needs at least " << MinPointCount(model)
          << " valid pairs";
      *error = oss.str();
    }
    return false;
  }

  if (model == PlanarModel::kAffine) {
    return FitAffineMatrix(pairs, matrix, error);
  }
  return FitHomographyMatrix(pairs, matrix, error);
}

cv::Point2d ApplyMatrix(PlanarModel model,
                        const cv::Mat& matrix,
                        const cv::Point2d& source) {
  if (matrix.empty()) {
    return cv::Point2d(std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::quiet_NaN());
  }

  if (model == PlanarModel::kAffine) {
    return cv::Point2d(matrix.at<double>(0, 0) * source.x +
                           matrix.at<double>(0, 1) * source.y +
                           matrix.at<double>(0, 2),
                       matrix.at<double>(1, 0) * source.x +
                           matrix.at<double>(1, 1) * source.y +
                           matrix.at<double>(1, 2));
  }

  const double numerator_x = matrix.at<double>(0, 0) * source.x +
                             matrix.at<double>(0, 1) * source.y +
                             matrix.at<double>(0, 2);
  const double numerator_y = matrix.at<double>(1, 0) * source.x +
                             matrix.at<double>(1, 1) * source.y +
                             matrix.at<double>(1, 2);
  const double denominator = matrix.at<double>(2, 0) * source.x +
                             matrix.at<double>(2, 1) * source.y +
                             matrix.at<double>(2, 2);
  if (std::abs(denominator) < 1e-12) {
    return cv::Point2d(std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::quiet_NaN());
  }
  return cv::Point2d(numerator_x / denominator, numerator_y / denominator);
}

std::optional<double> EvaluateLeaveOneOutRms(PlanarModel model,
                                             const std::vector<PlanarPair>& pairs) {
  if (static_cast<int>(pairs.size()) <= MinPointCount(model)) {
    return std::nullopt;
  }

  double sum_sq = 0.0;
  int count = 0;
  for (std::size_t excluded = 0; excluded < pairs.size(); ++excluded) {
    std::vector<PlanarPair> subset;
    subset.reserve(pairs.size() - 1);
    for (std::size_t i = 0; i < pairs.size(); ++i) {
      if (i != excluded) {
        subset.push_back(pairs[i]);
      }
    }

    cv::Mat matrix;
    std::string error;
    if (!FitMatrix(model, subset, &matrix, &error)) {
      return std::nullopt;
    }

    const cv::Point2d predicted = ApplyMatrix(model, matrix, pairs[excluded].source);
    if (!std::isfinite(predicted.x) || !std::isfinite(predicted.y)) {
      return std::nullopt;
    }
    const double dx = predicted.x - pairs[excluded].target.x;
    const double dy = predicted.y - pairs[excluded].target.y;
    sum_sq += dx * dx + dy * dy;
    ++count;
  }

  if (count == 0) {
    return std::nullopt;
  }
  return std::sqrt(sum_sq / static_cast<double>(count));
}

}  // namespace

const char* PlanarModelName(PlanarModel model) {
  switch (model) {
    case PlanarModel::kAffine:
      return "affine";
    case PlanarModel::kHomography:
      return "homography";
    default:
      return "unknown";
  }
}

int MinPointCount(PlanarModel model) {
  return model == PlanarModel::kHomography ? 4 : 3;
}

std::optional<PlanarModel> ParsePlanarModel(const std::string& text) {
  if (text == "affine") {
    return PlanarModel::kAffine;
  }
  if (text == "homography" || text == "perspective") {
    return PlanarModel::kHomography;
  }
  return std::nullopt;
}

cv::Point2d ApplyPlanarFit(const FitReport& fit, const cv::Point2d& source) {
  return ApplyMatrix(fit.model, fit.matrix, source);
}

bool FitPlanar(PlanarModel model,
               const std::vector<PlanarPair>& input_pairs,
               FitReport* report,
               std::string* error) {
  if (report == nullptr) {
    if (error != nullptr) {
      *error = "report output is null";
    }
    return false;
  }

  const std::vector<PlanarPair> pairs = ValidPairsOnly(input_pairs);
  cv::Mat matrix;
  if (!FitMatrix(model, pairs, &matrix, error)) {
    return false;
  }

  FitReport result;
  result.model = model;
  result.matrix = matrix;
  result.valid_count = pairs.size();

  double sum = 0.0;
  double sum_sq = 0.0;
  for (const PlanarPair& pair : pairs) {
    const cv::Point2d predicted = ApplyMatrix(model, matrix, pair.source);
    if (!std::isfinite(predicted.x) || !std::isfinite(predicted.y)) {
      continue;
    }
    Residual residual;
    residual.label = pair.label;
    residual.predicted = predicted;
    residual.dx = predicted.x - pair.target.x;
    residual.dy = predicted.y - pair.target.y;
    residual.error = std::sqrt(residual.dx * residual.dx + residual.dy * residual.dy);
    sum += residual.error;
    sum_sq += residual.error * residual.error;
    result.training_max = std::max(result.training_max, residual.error);
    result.residuals.push_back(residual);
  }

  if (!result.residuals.empty()) {
    const double count = static_cast<double>(result.residuals.size());
    result.training_mean = sum / count;
    result.training_rms = std::sqrt(sum_sq / count);
  }
  result.leave_one_out_rms = EvaluateLeaveOneOutRms(model, pairs);

  *report = result;
  return true;
}

double FitScore(const FitReport& report) {
  return report.leave_one_out_rms.has_value() ? *report.leave_one_out_rms
                                              : report.training_rms;
}

bool FitBestPlanar(const std::vector<PlanarModel>& models,
                   const std::vector<PlanarPair>& pairs,
                   BestPlanarFitReport* report,
                   std::string* error) {
  if (report == nullptr) {
    if (error != nullptr) {
      *error = "report output is null";
    }
    return false;
  }

  BestPlanarFitReport result;
  bool any_ok = false;
  bool any_cross_validated = false;
  for (PlanarModel model : models) {
    PlanarCandidateReport candidate;
    candidate.model = model;
    std::string fit_error;
    if (FitPlanar(model, pairs, &candidate.report, &fit_error)) {
      candidate.ok = true;
      candidate.score = FitScore(candidate.report);
      any_ok = true;
      if (candidate.report.leave_one_out_rms.has_value()) {
        any_cross_validated = true;
      }
    } else {
      candidate.error = fit_error;
    }
    result.candidates.push_back(candidate);
  }

  if (!any_ok) {
    if (error != nullptr) {
      *error = "failed to fit any planar model";
    }
    *report = result;
    return false;
  }

  double best_score = std::numeric_limits<double>::infinity();
  bool selected = false;
  for (std::size_t i = 0; i < result.candidates.size(); ++i) {
    PlanarCandidateReport& candidate = result.candidates[i];
    if (!candidate.ok) {
      continue;
    }
    if (any_cross_validated && !candidate.report.leave_one_out_rms.has_value()) {
      candidate.score = std::numeric_limits<double>::infinity();
    }
    if (!selected || candidate.score < best_score) {
      result.selected = candidate.report;
      result.selected_index = i;
      best_score = candidate.score;
      selected = true;
    }
  }

  if (!selected) {
    for (std::size_t i = 0; i < result.candidates.size(); ++i) {
      const PlanarCandidateReport& candidate = result.candidates[i];
      if (candidate.ok) {
        result.selected = candidate.report;
        result.selected_index = i;
        selected = true;
        break;
      }
    }
  }

  *report = result;
  return selected;
}

std::vector<double> FlattenCoefficients(const FitReport& report) {
  std::vector<double> coefficients;
  if (report.matrix.empty()) {
    return coefficients;
  }
  if (report.model == PlanarModel::kAffine) {
    coefficients.reserve(6);
    for (int row = 0; row < 2; ++row) {
      for (int col = 0; col < 3; ++col) {
        coefficients.push_back(report.matrix.at<double>(row, col));
      }
    }
    return coefficients;
  }

  coefficients.reserve(9);
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      coefficients.push_back(report.matrix.at<double>(row, col));
    }
  }
  return coefficients;
}

}  // namespace calibration
}  // namespace letbe
