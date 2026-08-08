#pragma once

#include <limits>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace letbe {
namespace calibration {

enum class PlanarModel {
  kAffine,
  kHomography,
};

struct PlanarPair {
  std::string label;
  cv::Point2d source;
  cv::Point2d target;
};

struct Residual {
  std::string label;
  cv::Point2d predicted;
  double dx = 0.0;
  double dy = 0.0;
  double error = 0.0;
};

struct FitReport {
  PlanarModel model = PlanarModel::kAffine;
  cv::Mat matrix;
  std::size_t valid_count = 0;
  double training_mean = 0.0;
  double training_rms = 0.0;
  double training_max = 0.0;
  std::optional<double> leave_one_out_rms;
  std::vector<Residual> residuals;
};

struct PlanarCandidateReport {
  PlanarModel model = PlanarModel::kAffine;
  bool ok = false;
  std::string error;
  FitReport report;
  double score = std::numeric_limits<double>::infinity();
};

struct BestPlanarFitReport {
  FitReport selected;
  std::vector<PlanarCandidateReport> candidates;
  std::size_t selected_index = 0;
};

const char* PlanarModelName(PlanarModel model);
int MinPointCount(PlanarModel model);
std::optional<PlanarModel> ParsePlanarModel(const std::string& text);

cv::Point2d ApplyPlanarFit(const FitReport& fit, const cv::Point2d& source);

bool FitPlanar(PlanarModel model,
               const std::vector<PlanarPair>& pairs,
               FitReport* report,
               std::string* error);

double FitScore(const FitReport& report);

bool FitBestPlanar(const std::vector<PlanarModel>& models,
                   const std::vector<PlanarPair>& pairs,
                   BestPlanarFitReport* report,
                   std::string* error);

std::vector<double> FlattenCoefficients(const FitReport& report);

}  // namespace calibration
}  // namespace letbe
