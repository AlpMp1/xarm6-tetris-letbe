#include "bd_csv_utils.h"

#include "letbe/calibration_fit.h"

#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace {

enum class CliModel {
  kAffine,
  kHomography,
  kAuto,
};

std::optional<CliModel> ParseCliModel(const std::string& text) {
  if (text == "affine") {
    return CliModel::kAffine;
  }
  if (text == "homography" || text == "perspective") {
    return CliModel::kHomography;
  }
  if (text == "auto") {
    return CliModel::kAuto;
  }
  return std::nullopt;
}

letbe::calibration::PlanarModel ToPlanarModel(CliModel model) {
  return model == CliModel::kHomography
             ? letbe::calibration::PlanarModel::kHomography
             : letbe::calibration::PlanarModel::kAffine;
}

std::vector<letbe::calibration::PlanarPair> LoadValidPairs(
    const std::string& input_path) {
  std::vector<letbe::calibration::PlanarPair> pairs;
  const auto rows = letbe::bd::LoadCalibrationRows(input_path);
  for (const auto& row : rows) {
    if (!row.pixel_x.has_value() || !row.pixel_y.has_value() ||
        !row.robot_x.has_value() || !row.robot_y.has_value()) {
      continue;
    }
    pairs.push_back(letbe::calibration::PlanarPair{
        row.label,
        cv::Point2d(*row.pixel_x, *row.pixel_y),
        cv::Point2d(*row.robot_x, *row.robot_y)});
  }
  return pairs;
}

void PrintUsage() {
  std::cout
      << "Usage: bd_planar_fit --input <pairs.csv> [--model affine|homography|auto]\n"
      << "                     [--transform-name pick_transform|place_transform]\n";
}

void PrintYamlSnippet(const std::string& transform_name,
                      const letbe::calibration::FitReport& fit) {
  std::cout << "yaml_snippet_begin\n";
  std::cout << "calibration:\n";
  std::cout << "  " << transform_name << ":\n";
  std::cout << "    type: \"" << letbe::calibration::PlanarModelName(fit.model)
            << "\"\n";
  std::cout << "    coefficients: [";

  const std::vector<double> coefficients = letbe::calibration::FlattenCoefficients(fit);
  for (std::size_t i = 0; i < coefficients.size(); ++i) {
    if (i > 0) {
      std::cout << ", ";
    }
    std::cout << std::setprecision(15) << coefficients[i];
  }
  std::cout << "]\n";
  std::cout << "yaml_snippet_end\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string input_path;
  std::string model_text = "auto";
  std::string transform_name = "pick_transform";
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--input" && i + 1 < argc) {
      input_path = argv[++i];
    } else if (arg == "--model" && i + 1 < argc) {
      model_text = argv[++i];
    } else if (arg == "--transform-name" && i + 1 < argc) {
      transform_name = argv[++i];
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

  const auto parsed_model = ParseCliModel(model_text);
  if (!parsed_model.has_value()) {
    std::cerr << "Invalid model: " << model_text << "\n";
    return 1;
  }

  const std::vector<letbe::calibration::PlanarPair> pairs = LoadValidPairs(input_path);
  if (pairs.empty()) {
    std::cerr << "[bd_planar_fit] no valid planar pairs in " << input_path << "\n";
    return 1;
  }

  std::vector<letbe::calibration::PlanarModel> candidates;
  if (*parsed_model == CliModel::kAuto) {
    candidates = {letbe::calibration::PlanarModel::kAffine,
                  letbe::calibration::PlanarModel::kHomography};
  } else {
    candidates = {ToPlanarModel(*parsed_model)};
  }

  bool found_any = false;
  letbe::calibration::FitReport best_fit;
  double best_score = std::numeric_limits<double>::infinity();

  for (const letbe::calibration::PlanarModel candidate : candidates) {
    letbe::calibration::FitReport fit;
    std::string error;
    if (!letbe::calibration::FitPlanar(candidate, pairs, &fit, &error)) {
      std::cout << "[bd_planar_fit] skip "
                << letbe::calibration::PlanarModelName(candidate)
                << ": " << error << "\n";
      continue;
    }

    const double score = fit.leave_one_out_rms.has_value()
                             ? *fit.leave_one_out_rms
                             : fit.training_rms;

    std::cout << std::fixed << std::setprecision(4)
              << "[bd_planar_fit] candidate="
              << letbe::calibration::PlanarModelName(candidate)
              << " training_rms_mm=" << fit.training_rms
              << " training_max_mm=" << fit.training_max;
    if (fit.leave_one_out_rms.has_value()) {
      std::cout << " leave_one_out_rms_mm=" << *fit.leave_one_out_rms;
    } else {
      std::cout << " leave_one_out_rms_mm=N/A";
    }
    std::cout << "\n";

    if (!found_any || score < best_score) {
      found_any = true;
      best_fit = fit;
      best_score = score;
    }
  }

  if (!found_any) {
    std::cerr << "[bd_planar_fit] failed to fit any model\n";
    return 1;
  }

  std::cout << std::fixed << std::setprecision(4)
            << "[bd_planar_fit] selected_model="
            << letbe::calibration::PlanarModelName(best_fit.model)
            << " training_rms_mm=" << best_fit.training_rms
            << " training_max_mm=" << best_fit.training_max;
  if (best_fit.leave_one_out_rms.has_value()) {
    std::cout << " leave_one_out_rms_mm=" << *best_fit.leave_one_out_rms;
  }
  std::cout << "\n";

  PrintYamlSnippet(transform_name, best_fit);
  return 0;
}
