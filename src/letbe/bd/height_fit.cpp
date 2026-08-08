#include "bd_csv_utils.h"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace {

// Height fitting only needs robot-space XY and the observed Z.
// This keeps the tool aligned with the execution model:
// z = a*x + b*y + c
struct HeightPair {
  std::string label;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

enum class HeightFitModel {
  kPlane,
  kQuadratic,
};

struct ErrorStats {
  std::size_t count = 0;
  double mean = 0.0;
  double rms = 0.0;
  double max = 0.0;
};

std::vector<HeightPair> LoadValidHeightPairs(const std::string& input_path) {
  std::vector<HeightPair> pairs;
  const auto rows = letbe::bd::LoadCalibrationRows(input_path);
  for (const auto& row : rows) {
    if (!row.robot_x.has_value() || !row.robot_y.has_value() || !row.robot_z.has_value()) {
      continue;
    }
    pairs.push_back(HeightPair{row.label, *row.robot_x, *row.robot_y, *row.robot_z});
  }
  return pairs;
}

void PrintUsage() {
  std::cout
      << "Usage: bd_height_fit --input <pairs.csv> "
      << "[--model-name pick_z_model|place_z_model] "
      << "[--fit-model plane|quadratic]\n";
}

bool FitPlane(const std::vector<HeightPair>& pairs,
              HeightFitModel model,
              cv::Mat* coefficients,
              std::string* error) {
  if (coefficients == nullptr) {
    return false;
  }
  const int terms = model == HeightFitModel::kQuadratic ? 6 : 3;
  if (pairs.size() < static_cast<std::size_t>(terms)) {
    if (error != nullptr) {
      *error = "height fit needs at least " + std::to_string(terms) +
               " valid robot_x/robot_y/robot_z rows";
    }
    return false;
  }

  cv::Mat design(static_cast<int>(pairs.size()), terms, CV_64F);
  cv::Mat observed(static_cast<int>(pairs.size()), 1, CV_64F);
  for (int i = 0; i < static_cast<int>(pairs.size()); ++i) {
    const HeightPair& pair = pairs[static_cast<std::size_t>(i)];
    if (model == HeightFitModel::kQuadratic) {
      design.at<double>(i, 0) = pair.x * pair.x;
      design.at<double>(i, 1) = pair.y * pair.y;
      design.at<double>(i, 2) = pair.x * pair.y;
      design.at<double>(i, 3) = pair.x;
      design.at<double>(i, 4) = pair.y;
      design.at<double>(i, 5) = 1.0;
    } else {
      design.at<double>(i, 0) = pair.x;
      design.at<double>(i, 1) = pair.y;
      design.at<double>(i, 2) = 1.0;
    }
    observed.at<double>(i, 0) = pair.z;
  }

  cv::Mat solution;
  // SVD is preferred here because it behaves better than a direct inverse when
  // the sampled points are not perfectly conditioned.
  if (!cv::solve(design, observed, solution, cv::DECOMP_SVD) || solution.rows != terms) {
    if (error != nullptr) {
      *error = "OpenCV least-squares solve failed";
    }
    return false;
  }

  *coefficients = solution;
  return true;
}

double EvaluateModel(HeightFitModel model,
                     const cv::Mat& coefficients,
                     const HeightPair& pair) {
  if (model == HeightFitModel::kQuadratic) {
    return coefficients.at<double>(0, 0) * pair.x * pair.x +
           coefficients.at<double>(1, 0) * pair.y * pair.y +
           coefficients.at<double>(2, 0) * pair.x * pair.y +
           coefficients.at<double>(3, 0) * pair.x +
           coefficients.at<double>(4, 0) * pair.y +
           coefficients.at<double>(5, 0);
  }
  return coefficients.at<double>(0, 0) * pair.x +
         coefficients.at<double>(1, 0) * pair.y +
         coefficients.at<double>(2, 0);
}

ErrorStats EvaluateFit(HeightFitModel model,
                       const cv::Mat& coefficients,
                       const std::vector<HeightPair>& pairs) {
  ErrorStats stats;
  double sum = 0.0;
  double sum_sq = 0.0;
  for (const auto& pair : pairs) {
    const double predicted = EvaluateModel(model, coefficients, pair);
    const double error = predicted - pair.z;
    const double abs_error = std::abs(error);
    ++stats.count;
    sum += abs_error;
    sum_sq += error * error;
    stats.max = std::max(stats.max, abs_error);
  }
  if (stats.count > 0) {
    stats.mean = sum / static_cast<double>(stats.count);
    stats.rms = std::sqrt(sum_sq / static_cast<double>(stats.count));
  }
  return stats;
}

std::optional<double> EvaluateLeaveOneOutRms(HeightFitModel model,
                                            const std::vector<HeightPair>& pairs) {
  const std::size_t terms = model == HeightFitModel::kQuadratic ? 6 : 3;
  if (pairs.size() <= terms) {
    return std::nullopt;
  }

  double sum_sq = 0.0;
  int count = 0;
  for (std::size_t excluded = 0; excluded < pairs.size(); ++excluded) {
    std::vector<HeightPair> subset;
    subset.reserve(pairs.size() - 1);
    for (std::size_t i = 0; i < pairs.size(); ++i) {
      if (i != excluded) {
        subset.push_back(pairs[i]);
      }
    }

    cv::Mat coefficients;
    std::string error;
    if (!FitPlane(subset, model, &coefficients, &error)) {
      return std::nullopt;
    }

    const double predicted = EvaluateModel(model, coefficients, pairs[excluded]);
    const double error_value = predicted - pairs[excluded].z;
    sum_sq += error_value * error_value;
    ++count;
  }

  if (count == 0) {
    return std::nullopt;
  }
  return std::sqrt(sum_sq / static_cast<double>(count));
}

void PrintYamlSnippet(const std::string& model_name,
                      HeightFitModel model,
                      const cv::Mat& coefficients) {
  // The snippet is formatted to drop straight into move_service.pick_z_model or
  // move_service.place_z_model.
  std::cout << "yaml_snippet_begin\n";
  std::cout << "move_service:\n";
  std::cout << "  " << model_name << ":\n";
  std::cout << "    type: \"" << (model == HeightFitModel::kQuadratic ? "quadratic" : "plane")
            << "\"\n";
  std::cout << "    coefficients: [";
  for (int i = 0; i < coefficients.rows; ++i) {
    if (i > 0) {
      std::cout << ", ";
    }
    std::cout << std::setprecision(15) << coefficients.at<double>(i, 0);
  }
  std::cout << "]\n";
  std::cout << "yaml_snippet_end\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string input_path;
  std::string model_name = "pick_z_model";
  HeightFitModel fit_model = HeightFitModel::kPlane;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--input" && i + 1 < argc) {
      input_path = argv[++i];
    } else if (arg == "--model-name" && i + 1 < argc) {
      model_name = argv[++i];
    } else if (arg == "--fit-model" && i + 1 < argc) {
      const std::string raw = argv[++i];
      if (raw == "plane" || raw == "linear") {
        fit_model = HeightFitModel::kPlane;
      } else if (raw == "quadratic" || raw == "quad") {
        fit_model = HeightFitModel::kQuadratic;
      } else {
        std::cerr << "Invalid --fit-model, expected plane or quadratic\n";
        return 1;
      }
    } else if (arg == "--help" || arg == "-h") {
      PrintUsage();
      return 0;
    } else {
      std::cerr << "Unknown argument: " << arg << "\n";
      PrintUsage();
      return 1;
    }
  }

  if (input_path.empty()) {
    PrintUsage();
    return 1;
  }

  if (model_name != "pick_z_model" && model_name != "place_z_model") {
    std::cerr << "Invalid --model-name, expected pick_z_model or place_z_model\n";
    return 1;
  }

  const std::vector<HeightPair> pairs = LoadValidHeightPairs(input_path);
  if (pairs.empty()) {
    std::cerr << "[bd_height_fit] no valid robot_x/robot_y/robot_z rows in "
              << input_path << "\n";
    return 1;
  }

  cv::Mat coefficients;
  std::string error;
  if (!FitPlane(pairs, fit_model, &coefficients, &error)) {
    std::cerr << "[bd_height_fit] " << error << "\n";
    return 1;
  }

  const ErrorStats stats = EvaluateFit(fit_model, coefficients, pairs);
  const std::optional<double> loo_rms = EvaluateLeaveOneOutRms(fit_model, pairs);

  std::cout << std::fixed << std::setprecision(4)
            << "[bd_height_fit] model_name=" << model_name
            << " fit_model=" << (fit_model == HeightFitModel::kQuadratic ? "quadratic" : "plane")
            << " training_rms_mm=" << stats.rms
            << " training_max_mm=" << stats.max;
  if (loo_rms.has_value()) {
    std::cout << " leave_one_out_rms_mm=" << *loo_rms;
  } else {
    std::cout << " leave_one_out_rms_mm=N/A";
  }
  std::cout << "\n";

  PrintYamlSnippet(model_name, fit_model, coefficients);
  return 0;
}
