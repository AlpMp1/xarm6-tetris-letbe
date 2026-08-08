#include "bd_csv_utils.h"

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

namespace {

struct PickerContext {
  cv::Mat display;
  std::filesystem::path csv_path;
  std::string label;
  cv::Point picked_point{-1, -1};
  bool clicked = false;
};

void PrintUsage(const std::filesystem::path& executable_path) {
  std::cout << "Usage: " << executable_path.filename().string()
            << " --image image.png [--label p01] [--append calibration_pairs.csv]\n";
}

void OnMouse(int event, int x, int y, int, void* userdata) {
  if (event != cv::EVENT_LBUTTONDOWN || userdata == nullptr) {
    return;
  }

  auto* context = static_cast<PickerContext*>(userdata);
  context->picked_point = cv::Point(x, y);
  context->clicked = true;
  cv::circle(context->display, context->picked_point, 5, cv::Scalar(0, 0, 255), -1);
  cv::putText(context->display, std::to_string(x) + "," + std::to_string(y),
              context->picked_point + cv::Point(10, -10),
              cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 1,
              cv::LINE_AA);
}

}  // namespace

int main(int argc, char** argv) {
  const std::filesystem::path executable_path =
      argc > 0 ? std::filesystem::path(argv[0]) : std::filesystem::current_path();

  std::filesystem::path image_path;
  std::filesystem::path csv_path;
  std::string label;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if ((arg == "--help" || arg == "-h")) {
      PrintUsage(executable_path);
      return 0;
    } else if (arg == "--image" && i + 1 < argc) {
      image_path = argv[++i];
    } else if (arg == "--append" && i + 1 < argc) {
      csv_path = argv[++i];
    } else if (arg == "--label" && i + 1 < argc) {
      label = argv[++i];
    } else {
      std::cerr << "unknown or incomplete argument: " << arg << "\n";
      PrintUsage(executable_path);
      return 1;
    }
  }

  if (image_path.empty()) {
    PrintUsage(executable_path);
    std::cerr << "missing required --image\n";
    return 1;
  }
  if (!csv_path.empty() && label.empty()) {
    std::cerr << "--append requires --label\n";
    return 1;
  }

  PickerContext context;
  context.display = cv::imread(image_path.string(), cv::IMREAD_COLOR);
  context.csv_path = csv_path;
  context.label = label;
  if (context.display.empty()) {
    std::cerr << "failed to load image: " << image_path << "\n";
    return 1;
  }

  const std::string window_name = "letbe_pixel_picker";
  cv::namedWindow(window_name, cv::WINDOW_NORMAL);
  cv::setMouseCallback(window_name, OnMouse, &context);

  while (true) {
    cv::imshow(window_name, context.display);
    const int key = cv::waitKey(10);
    if (key == 27 || key == 'q' || key == 'Q') {
      break;
    }
    if (!context.clicked) {
      continue;
    }

    std::cout << "[bd_pixel_picker] pixel=(" << context.picked_point.x << ", "
              << context.picked_point.y << ")\n";
    if (!context.csv_path.empty()) {
      std::vector<letbe::bd::CalibrationPairRow> rows =
          letbe::bd::LoadCalibrationRows(context.csv_path);
      letbe::bd::CalibrationPairRow* row =
          letbe::bd::FindOrCreateCalibrationRow(&rows, context.label);
      row->pixel_x = static_cast<double>(context.picked_point.x);
      row->pixel_y = static_cast<double>(context.picked_point.y);
      if (!letbe::bd::SaveCalibrationRows(context.csv_path, rows)) {
        std::cerr << "failed to update csv: " << context.csv_path << "\n";
        return 1;
      }
      std::cout << "[bd_pixel_picker] updated csv=" << context.csv_path
                << " label=" << context.label << "\n";
    }
    break;
  }

  cv::destroyAllWindows();
  return 0;
}
