#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include <opencv2/imgcodecs.hpp>

#include "letbe/tray_grid_mvp.h"

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "usage: tray_grid_mvp_node INPUT_IMAGE OUTPUT_DIRECTORY\n";
    return 2;
  }

  const std::filesystem::path input_path(argv[1]);
  const std::filesystem::path output_directory(argv[2]);
  const cv::Mat image = cv::imread(input_path.string());
  if (image.empty()) {
    std::cerr << "status=INVALID_IMAGE input=" << input_path << '\n';
    return 3;
  }

  const letbe::calibration::TrayGridResult result =
      letbe::calibration::DetectTrayGrid(image);
  std::cout << "status=" << result.status
            << " candidates=" << result.candidate_count
            << " row_candidates=" << result.row_candidate_count
            << " selected_rows=" << result.selected_row_count
            << " grid_candidates=" << result.grid_candidate_count
            << " accepted=" << result.points.size()
            << " grid=" << result.columns << 'x' << result.rows
            << " mean_x_spacing_px=" << result.mean_x_spacing_px
            << " mean_y_spacing_px=" << result.mean_y_spacing_px
            << " max_residual_px=" << result.max_grid_residual_px << '\n';
  if (!result.ok) {
    std::error_code debug_directory_error;
    std::filesystem::create_directories(output_directory,
                                        debug_directory_error);
    if (!debug_directory_error && !result.candidate_mask.empty()) {
      cv::imwrite((output_directory / "tray_candidates_mask.png").string(),
                  result.candidate_mask);
    }
    return 4;
  }

  std::error_code directory_error;
  std::filesystem::create_directories(output_directory, directory_error);
  if (directory_error) {
    std::cerr << "cannot create output directory: "
              << directory_error.message() << '\n';
    return 5;
  }

  const std::filesystem::path mask_path =
      output_directory / "tray_candidates_mask.png";
  const std::filesystem::path annotated_path =
      output_directory / "tray_grid_annotated.png";
  const std::filesystem::path csv_path =
      output_directory / "tray_grid_result.csv";

  const cv::Mat annotated =
      letbe::calibration::DrawTrayGridResult(image, result);
  if (!cv::imwrite(mask_path.string(), result.candidate_mask) ||
      !cv::imwrite(annotated_path.string(), annotated)) {
    std::cerr << "failed to write PNG results\n";
    return 6;
  }

  std::ofstream csv(csv_path);
  if (!csv.is_open() ||
      !letbe::calibration::WriteTrayGridCsv(result, csv)) {
    std::cerr << "failed to write CSV result\n";
    return 7;
  }
  csv.close();
  if (!csv) {
    std::cerr << "failed to finish CSV result\n";
    return 7;
  }

  std::cout << "mask=" << mask_path << '\n'
            << "annotated=" << annotated_path << '\n'
            << "csv=" << csv_path << '\n';
  return 0;
}
