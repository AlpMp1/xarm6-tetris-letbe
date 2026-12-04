#include "bd_csv_utils.h"

#include "letbe/pick_square_extractor.h"
#include "letbe/RefineTopFace.h"
#include "letbe/target.h"
#include "letbe/vision_pipeline.h"

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <ros/ros.h>
#include <sensor_msgs/image_encodings.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace {

enum class CenterMode {
  kRect,
  kTopFace,
};

enum class TopFaceMethod {
  kRelative,
  kAbsolute,
};

enum class TopFaceBackend {
  kHsv,
  kYolo,
};

struct Options {
  std::filesystem::path image_path;
  std::filesystem::path csv_path;
  std::filesystem::path debug_output_path;
  std::filesystem::path mask_output_path;
  std::filesystem::path top_mask_output_path;
  std::string label_prefix = "p";
  int start_index = 1;
  int max_count = 0;
  int expected_count = 0;

  bool use_kmeans = true;
  int kmeans_clusters = 3;
  int kmeans_attempts = 3;
  int erode_kernel_size = 2;
  double min_area = 2000.0;
  double max_area = 20000.0;
  double ratio_min = 0.70;
  double ratio_max = 1.30;
  double row_tolerance_ratio = 0.80;

  CenterMode center_mode = CenterMode::kTopFace;
  TopFaceBackend top_face_backend = TopFaceBackend::kHsv;
  TopFaceMethod top_face_method = TopFaceMethod::kRelative;
  bool fallback_to_rect = false;
  std::string yolo_model_path;
  std::string yolo_service_name = "/letbe/yolo_top_face_refine";
  int yolo_imgsz = 320;
  double yolo_conf = 0.25;
  int yolo_roi_expand_px = 18;
  bool yolo_fallback_to_hsv = true;
  int roi_expand = 10;
  double top_v_percentile = 65.0;
  double top_v_offset = 5.0;
  double top_v_min = 0.0;
  double top_v_max = 170.0;
  double top_s_min = 20.0;
  double top_s_max = 255.0;
  double top_h_min = -1.0;
  double top_h_max = -1.0;
  int top_open_size = 3;
  int top_close_size = 7;
  double top_area_ratio_min = 0.35;
  double top_area_ratio_max = 1.05;
  double top_ratio_min = 0.60;
  double top_ratio_max = 1.60;
  double top_approx_epsilon_ratio = 0.025;
};

struct Detection {
  cv::Point2d center;
  cv::Point2d formal_pick_point;
  std::vector<cv::Point2f> coarse_corners;
  std::vector<cv::Point2f> top_corners;
  cv::RotatedRect coarse_rect;
  cv::RotatedRect top_rect;
  double coarse_area = 0.0;
  double top_area = 0.0;
  double ratio = 0.0;
  double top_area_ratio = 0.0;
  double top_v_threshold = -1.0;
  bool refined = false;
  bool used_rect_fallback = false;
  std::string label;
};

void PrintUsage(const std::filesystem::path& executable_path) {
  std::cout
      << "Usage: " << executable_path.filename().string() << " --image image.png\n"
      << "       [--append pick_pairs.csv] [--debug-output debug.png]\n"
      << "       [--mask-output formal_mask.png] [--top-mask-output top_mask.png]\n"
      << "       [--label-prefix p] [--start-index 1] [--start-label p01]\n"
      << "       [--max-count 16] [--expected-count 16]\n"
      << "       [--use-kmeans 1] [--kmeans-clusters 3] [--kmeans-attempts 3]\n"
      << "       [--erode-size 2] [--min-area 2000] [--max-area 20000]\n"
      << "       [--ratio-min 0.70] [--ratio-max 1.30]\n"
      << "       [--center-mode top-face|rect] [--fallback-to-rect 0]\n"
      << "       [--top-method relative|absolute] [--roi-expand 10]\n"
      << "       [--top-v-percentile 65] [--top-v-offset 5]\n"
      << "       [--top-v-min 0] [--top-v-max 170]\n"
      << "       [--top-s-min 20] [--top-s-max 255]\n"
      << "       [--top-h-min -1] [--top-h-max -1]\n"
      << "       [--top-open-size 3] [--top-close-size 7]\n"
      << "       [--top-area-ratio-min 0.35] [--top-area-ratio-max 1.05]\n"
      << "       [--top-ratio-min 0.60] [--top-ratio-max 1.60]\n";
}

std::optional<double> ParseDouble(const std::string& text) {
  try {
    return std::stod(text);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

std::optional<int> ParseInt(const std::string& text) {
  try {
    return std::stoi(text);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

std::optional<bool> ParseBool(const std::string& text) {
  if (text == "1" || text == "true" || text == "TRUE" || text == "on" ||
      text == "ON") {
    return true;
  }
  if (text == "0" || text == "false" || text == "FALSE" || text == "off" ||
      text == "OFF") {
    return false;
  }
  return std::nullopt;
}

std::optional<CenterMode> ParseCenterMode(const std::string& text) {
  if (text == "rect") {
    return CenterMode::kRect;
  }
  if (text == "top-face" || text == "top_face" || text == "topface") {
    return CenterMode::kTopFace;
  }
  return std::nullopt;
}

std::optional<TopFaceMethod> ParseTopFaceMethod(const std::string& text) {
  if (text == "relative") {
    return TopFaceMethod::kRelative;
  }
  if (text == "absolute") {
    return TopFaceMethod::kAbsolute;
  }
  return std::nullopt;
}

bool ReadDoubleArg(int argc, char** argv, int* index, double* output) {
  if (*index + 1 >= argc || output == nullptr) {
    return false;
  }
  const std::optional<double> parsed = ParseDouble(argv[++(*index)]);
  if (!parsed.has_value()) {
    return false;
  }
  *output = *parsed;
  return true;
}

bool ReadIntArg(int argc, char** argv, int* index, int* output) {
  if (*index + 1 >= argc || output == nullptr) {
    return false;
  }
  const std::optional<int> parsed = ParseInt(argv[++(*index)]);
  if (!parsed.has_value()) {
    return false;
  }
  *output = *parsed;
  return true;
}

bool ReadBoolArg(int argc, char** argv, int* index, bool* output) {
  if (*index + 1 >= argc || output == nullptr) {
    return false;
  }
  const std::optional<bool> parsed = ParseBool(argv[++(*index)]);
  if (!parsed.has_value()) {
    return false;
  }
  *output = *parsed;
  return true;
}

bool ParseStartLabel(const std::string& text, std::string* prefix, int* index) {
  if (prefix == nullptr || index == nullptr || text.empty()) {
    return false;
  }
  std::size_t digit_begin = text.size();
  while (digit_begin > 0 &&
         std::isdigit(static_cast<unsigned char>(text[digit_begin - 1])) != 0) {
    --digit_begin;
  }
  if (digit_begin == text.size()) {
    return false;
  }
  const std::string parsed_prefix = text.substr(0, digit_begin);
  const std::optional<int> parsed_index = ParseInt(text.substr(digit_begin));
  if (!parsed_index.has_value() || *parsed_index <= 0) {
    return false;
  }
  *prefix = parsed_prefix;
  *index = *parsed_index;
  return true;
}

[[maybe_unused]] bool ParseArgs(int argc, char** argv, Options* options) {
  if (options == nullptr) {
    return false;
  }
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      PrintUsage(argc > 0 ? std::filesystem::path(argv[0]) : std::filesystem::path{});
      std::exit(0);
    } else if (arg == "--image" && i + 1 < argc) {
      options->image_path = argv[++i];
    } else if (arg == "--append" && i + 1 < argc) {
      options->csv_path = argv[++i];
    } else if (arg == "--debug-output" && i + 1 < argc) {
      options->debug_output_path = argv[++i];
    } else if (arg == "--mask-output" && i + 1 < argc) {
      options->mask_output_path = argv[++i];
    } else if (arg == "--top-mask-output" && i + 1 < argc) {
      options->top_mask_output_path = argv[++i];
    } else if (arg == "--label-prefix" && i + 1 < argc) {
      options->label_prefix = argv[++i];
    } else if (arg == "--start-label" && i + 1 < argc) {
      if (!ParseStartLabel(argv[++i], &options->label_prefix, &options->start_index)) {
        std::cerr << "invalid --start-label, expected format like p01 or p6\n";
        return false;
      }
    } else if (arg == "--start-index") {
      if (!ReadIntArg(argc, argv, &i, &options->start_index)) {
        std::cerr << "invalid --start-index\n";
        return false;
      }
    } else if (arg == "--max-count") {
      if (!ReadIntArg(argc, argv, &i, &options->max_count)) {
        std::cerr << "invalid --max-count\n";
        return false;
      }
    } else if (arg == "--expected-count") {
      if (!ReadIntArg(argc, argv, &i, &options->expected_count)) {
        std::cerr << "invalid --expected-count\n";
        return false;
      }
    } else if (arg == "--use-kmeans") {
      if (!ReadBoolArg(argc, argv, &i, &options->use_kmeans)) {
        std::cerr << "invalid --use-kmeans, expected 0/1 or true/false\n";
        return false;
      }
    } else if (arg == "--kmeans-clusters") {
      if (!ReadIntArg(argc, argv, &i, &options->kmeans_clusters)) {
        std::cerr << "invalid --kmeans-clusters\n";
        return false;
      }
    } else if (arg == "--kmeans-attempts") {
      if (!ReadIntArg(argc, argv, &i, &options->kmeans_attempts)) {
        std::cerr << "invalid --kmeans-attempts\n";
        return false;
      }
    } else if (arg == "--erode-size") {
      if (!ReadIntArg(argc, argv, &i, &options->erode_kernel_size)) {
        std::cerr << "invalid --erode-size\n";
        return false;
      }
    } else if (arg == "--min-area") {
      if (!ReadDoubleArg(argc, argv, &i, &options->min_area)) {
        std::cerr << "invalid --min-area\n";
        return false;
      }
    } else if (arg == "--max-area") {
      if (!ReadDoubleArg(argc, argv, &i, &options->max_area)) {
        std::cerr << "invalid --max-area\n";
        return false;
      }
    } else if (arg == "--ratio-min") {
      if (!ReadDoubleArg(argc, argv, &i, &options->ratio_min)) {
        std::cerr << "invalid --ratio-min\n";
        return false;
      }
    } else if (arg == "--ratio-max") {
      if (!ReadDoubleArg(argc, argv, &i, &options->ratio_max)) {
        std::cerr << "invalid --ratio-max\n";
        return false;
      }
    } else if (arg == "--center-mode" && i + 1 < argc) {
      const std::optional<CenterMode> parsed = ParseCenterMode(argv[++i]);
      if (!parsed.has_value()) {
        std::cerr << "invalid --center-mode, expected top-face or rect\n";
        return false;
      }
      options->center_mode = *parsed;
    } else if (arg == "--fallback-to-rect") {
      if (!ReadBoolArg(argc, argv, &i, &options->fallback_to_rect)) {
        std::cerr << "invalid --fallback-to-rect\n";
        return false;
      }
    } else if (arg == "--top-method" && i + 1 < argc) {
      const std::optional<TopFaceMethod> parsed = ParseTopFaceMethod(argv[++i]);
      if (!parsed.has_value()) {
        std::cerr << "invalid --top-method, expected relative or absolute\n";
        return false;
      }
      options->top_face_method = *parsed;
    } else if (arg == "--roi-expand") {
      if (!ReadIntArg(argc, argv, &i, &options->roi_expand)) {
        std::cerr << "invalid --roi-expand\n";
        return false;
      }
    } else if (arg == "--top-v-percentile") {
      if (!ReadDoubleArg(argc, argv, &i, &options->top_v_percentile)) {
        std::cerr << "invalid --top-v-percentile\n";
        return false;
      }
    } else if (arg == "--top-v-offset") {
      if (!ReadDoubleArg(argc, argv, &i, &options->top_v_offset)) {
        std::cerr << "invalid --top-v-offset\n";
        return false;
      }
    } else if (arg == "--top-v-min") {
      if (!ReadDoubleArg(argc, argv, &i, &options->top_v_min)) {
        std::cerr << "invalid --top-v-min\n";
        return false;
      }
    } else if (arg == "--top-v-max") {
      if (!ReadDoubleArg(argc, argv, &i, &options->top_v_max)) {
        std::cerr << "invalid --top-v-max\n";
        return false;
      }
    } else if (arg == "--top-s-min") {
      if (!ReadDoubleArg(argc, argv, &i, &options->top_s_min)) {
        std::cerr << "invalid --top-s-min\n";
        return false;
      }
    } else if (arg == "--top-s-max") {
      if (!ReadDoubleArg(argc, argv, &i, &options->top_s_max)) {
        std::cerr << "invalid --top-s-max\n";
        return false;
      }
    } else if (arg == "--top-h-min") {
      if (!ReadDoubleArg(argc, argv, &i, &options->top_h_min)) {
        std::cerr << "invalid --top-h-min\n";
        return false;
      }
    } else if (arg == "--top-h-max") {
      if (!ReadDoubleArg(argc, argv, &i, &options->top_h_max)) {
        std::cerr << "invalid --top-h-max\n";
        return false;
      }
    } else if (arg == "--top-open-size") {
      if (!ReadIntArg(argc, argv, &i, &options->top_open_size)) {
        std::cerr << "invalid --top-open-size\n";
        return false;
      }
    } else if (arg == "--top-close-size") {
      if (!ReadIntArg(argc, argv, &i, &options->top_close_size)) {
        std::cerr << "invalid --top-close-size\n";
        return false;
      }
    } else if (arg == "--top-area-ratio-min") {
      if (!ReadDoubleArg(argc, argv, &i, &options->top_area_ratio_min)) {
        std::cerr << "invalid --top-area-ratio-min\n";
        return false;
      }
    } else if (arg == "--top-area-ratio-max") {
      if (!ReadDoubleArg(argc, argv, &i, &options->top_area_ratio_max)) {
        std::cerr << "invalid --top-area-ratio-max\n";
        return false;
      }
    } else if (arg == "--top-ratio-min") {
      if (!ReadDoubleArg(argc, argv, &i, &options->top_ratio_min)) {
        std::cerr << "invalid --top-ratio-min\n";
        return false;
      }
    } else if (arg == "--top-ratio-max") {
      if (!ReadDoubleArg(argc, argv, &i, &options->top_ratio_max)) {
        std::cerr << "invalid --top-ratio-max\n";
        return false;
      }
    } else {
      std::cerr << "unknown or incomplete argument: " << arg << "\n";
      return false;
    }
  }

  if (options->image_path.empty()) {
    std::cerr << "missing required --image\n";
    return false;
  }
  if (options->start_index <= 0) {
    std::cerr << "--start-index must be positive\n";
    return false;
  }
  if (options->max_count < 0 || options->expected_count < 0) {
    std::cerr << "--max-count and --expected-count must be non-negative\n";
    return false;
  }
  if (options->kmeans_clusters <= 0 || options->kmeans_attempts <= 0) {
    std::cerr << "kmeans parameters must be positive\n";
    return false;
  }
  if (options->erode_kernel_size < 0) {
    std::cerr << "--erode-size must be non-negative\n";
    return false;
  }
  if (options->min_area < 0.0 || options->max_area <= options->min_area) {
    std::cerr << "invalid area range\n";
    return false;
  }
  if (options->ratio_min <= 0.0 || options->ratio_max < options->ratio_min) {
    std::cerr << "invalid ratio range\n";
    return false;
  }
  if (options->roi_expand < 0) {
    std::cerr << "--roi-expand must be non-negative\n";
    return false;
  }
  if (options->top_v_percentile < 0.0 || options->top_v_percentile > 100.0) {
    std::cerr << "--top-v-percentile must be in [0, 100]\n";
    return false;
  }
  if (options->top_v_min < 0.0 || options->top_v_max > 255.0 ||
      options->top_v_max < options->top_v_min) {
    std::cerr << "invalid top V range\n";
    return false;
  }
  if (options->top_s_min < 0.0 || options->top_s_max > 255.0 ||
      options->top_s_max < options->top_s_min) {
    std::cerr << "invalid top S range\n";
    return false;
  }
  if ((options->top_h_min >= 0.0 || options->top_h_max >= 0.0) &&
      (options->top_h_min < 0.0 || options->top_h_max > 179.0)) {
    std::cerr << "invalid top H range; use -1/-1 to disable hue filtering\n";
    return false;
  }
  if (options->top_open_size < 0 || options->top_close_size < 0) {
    std::cerr << "top morphology sizes must be non-negative\n";
    return false;
  }
  if (options->top_area_ratio_min < 0.0 ||
      options->top_area_ratio_max < options->top_area_ratio_min) {
    std::cerr << "invalid top area ratio range\n";
    return false;
  }
  if (options->top_ratio_min <= 0.0 || options->top_ratio_max < options->top_ratio_min) {
    std::cerr << "invalid top ratio range\n";
    return false;
  }
  return true;
}

letbe::AppConfig BuildAppConfig(const Options& options) {
  letbe::AppConfig config;
  config.vision.use_kmeans = options.use_kmeans;
  config.vision.kmeans_clusters = options.kmeans_clusters;
  config.vision.kmeans_attempts = options.kmeans_attempts;
  config.vision.erode_kernel_size = options.erode_kernel_size;
  config.vision.contour_min_area = options.min_area;
  config.vision.contour_max_area = options.max_area;
  config.vision.square_ratio_min = options.ratio_min;
  config.vision.square_ratio_max = options.ratio_max;
  return config;
}

std::vector<cv::Point2f> OrderCorners(std::vector<cv::Point2f> corners) {
  cv::Point2f center(0.0f, 0.0f);
  for (const cv::Point2f& corner : corners) {
    center += corner;
  }
  center *= 1.0f / static_cast<float>(corners.size());

  std::sort(corners.begin(), corners.end(), [&](const cv::Point2f& lhs,
                                                const cv::Point2f& rhs) {
    return std::atan2(lhs.y - center.y, lhs.x - center.x) <
           std::atan2(rhs.y - center.y, rhs.x - center.x);
  });
  return corners;
}

std::vector<cv::Point2f> OrderedRectCorners(const cv::RotatedRect& rect) {
  cv::Point2f points[4];
  rect.points(points);
  return OrderCorners(std::vector<cv::Point2f>(points, points + 4));
}

double Cross(const cv::Point2d& lhs, const cv::Point2d& rhs) {
  return lhs.x * rhs.y - lhs.y * rhs.x;
}

cv::Point2d DiagonalIntersection(const std::vector<cv::Point2f>& corners) {
  if (corners.size() != 4) {
    return cv::Point2d(std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::quiet_NaN());
  }
  const cv::Point2d p(corners[0].x, corners[0].y);
  const cv::Point2d r(corners[2].x - corners[0].x, corners[2].y - corners[0].y);
  const cv::Point2d q(corners[1].x, corners[1].y);
  const cv::Point2d s(corners[3].x - corners[1].x, corners[3].y - corners[1].y);
  const double denom = Cross(r, s);
  if (std::abs(denom) < 1e-9) {
    cv::Point2d average(0.0, 0.0);
    for (const cv::Point2f& corner : corners) {
      average += cv::Point2d(corner.x, corner.y);
    }
    return average * 0.25;
  }
  return p + r * (Cross(q - p, s) / denom);
}

std::vector<cv::Point2f> CornersFromContour(const std::vector<cv::Point>& contour,
                                            const cv::RotatedRect& fallback_rect,
                                            double epsilon_ratio) {
  std::vector<cv::Point> hull;
  cv::convexHull(contour, hull);
  std::vector<cv::Point> approx;
  if (hull.size() >= 4) {
    cv::approxPolyDP(hull, approx, epsilon_ratio * cv::arcLength(hull, true), true);
  }
  if (approx.size() == 4 && cv::isContourConvex(approx)) {
    std::vector<cv::Point2f> corners;
    corners.reserve(4);
    for (const cv::Point& point : approx) {
      corners.emplace_back(static_cast<float>(point.x), static_cast<float>(point.y));
    }
    return OrderCorners(corners);
  }
  return OrderedRectCorners(fallback_rect);
}

cv::Rect ExpandedBoundingRect(const cv::RotatedRect& rect,
                              int expand,
                              const cv::Size& image_size) {
  cv::Rect roi = rect.boundingRect();
  roi.x -= expand;
  roi.y -= expand;
  roi.width += 2 * expand;
  roi.height += 2 * expand;
  roi &= cv::Rect(0, 0, image_size.width, image_size.height);
  return roi;
}

cv::Mat BuildCandidateMaskRoi(const cv::Mat& formal_mask,
                              const cv::RotatedRect& rect,
                              const cv::Rect& roi) {
  cv::Mat rect_mask = cv::Mat::zeros(roi.size(), CV_8UC1);
  std::vector<cv::Point> polygon;
  for (const cv::Point2f& corner : OrderedRectCorners(rect)) {
    polygon.emplace_back(cvRound(corner.x) - roi.x, cvRound(corner.y) - roi.y);
  }
  cv::fillConvexPoly(rect_mask, polygon, cv::Scalar(255), cv::LINE_AA);

  cv::Mat candidate;
  cv::bitwise_and(formal_mask(roi), rect_mask, candidate);
  return candidate;
}

cv::Mat FillHoles(const cv::Mat& mask) {
  if (mask.empty()) {
    return mask;
  }
  cv::Mat bordered;
  cv::copyMakeBorder(mask, bordered, 1, 1, 1, 1, cv::BORDER_CONSTANT, cv::Scalar(0));
  cv::floodFill(bordered, cv::Point(0, 0), cv::Scalar(255));
  cv::Mat flood = bordered(cv::Rect(1, 1, mask.cols, mask.rows)).clone();
  cv::Mat flood_inv;
  cv::bitwise_not(flood, flood_inv);
  cv::Mat filled;
  cv::bitwise_or(mask, flood_inv, filled);
  return filled;
}

void ApplyMorphology(int operation, int kernel_size, cv::Mat* mask) {
  if (mask == nullptr || mask->empty() || kernel_size <= 0) {
    return;
  }
  const int normalized_size = kernel_size % 2 == 0 ? kernel_size + 1 : kernel_size;
  const cv::Mat kernel = cv::getStructuringElement(
      cv::MORPH_ELLIPSE, cv::Size(normalized_size, normalized_size));
  cv::morphologyEx(*mask, *mask, operation, kernel);
}

double Percentile(std::vector<double> values, double percentile) {
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const double clamped = std::max(0.0, std::min(100.0, percentile));
  const double position = (clamped / 100.0) * static_cast<double>(values.size() - 1);
  const std::size_t low = static_cast<std::size_t>(std::floor(position));
  const std::size_t high = static_cast<std::size_t>(std::ceil(position));
  const double fraction = position - static_cast<double>(low);
  return values[low] * (1.0 - fraction) + values[high] * fraction;
}

bool HueInRange(double hue, double h_min, double h_max) {
  if (h_min < 0.0 && h_max < 0.0) {
    return true;
  }
  if (h_min <= h_max) {
    return hue >= h_min && hue <= h_max;
  }
  return hue >= h_min || hue <= h_max;
}

cv::Mat BuildTopFaceMaskRoi(const cv::Mat& image_roi,
                            const cv::Mat& candidate_mask_roi,
                            const Options& options,
                            double* v_threshold) {
  if (v_threshold != nullptr) {
    *v_threshold = -1.0;
  }
  cv::Mat hsv;
  cv::cvtColor(image_roi, hsv, cv::COLOR_BGR2HSV);

  double threshold_v = options.top_v_max;
  if (options.top_face_method == TopFaceMethod::kRelative) {
    std::vector<double> v_values;
    v_values.reserve(static_cast<std::size_t>(cv::countNonZero(candidate_mask_roi)));
    for (int y = 0; y < hsv.rows; ++y) {
      for (int x = 0; x < hsv.cols; ++x) {
        if (candidate_mask_roi.at<unsigned char>(y, x) == 0) {
          continue;
        }
        const cv::Vec3b pixel = hsv.at<cv::Vec3b>(y, x);
        const double hue = pixel[0];
        const double sat = pixel[1];
        if (sat < options.top_s_min || sat > options.top_s_max ||
            !HueInRange(hue, options.top_h_min, options.top_h_max)) {
          continue;
        }
        v_values.push_back(pixel[2]);
      }
    }
    if (v_values.empty()) {
      for (int y = 0; y < hsv.rows; ++y) {
        for (int x = 0; x < hsv.cols; ++x) {
          if (candidate_mask_roi.at<unsigned char>(y, x) != 0) {
            v_values.push_back(hsv.at<cv::Vec3b>(y, x)[2]);
          }
        }
      }
    }
    threshold_v = Percentile(v_values, options.top_v_percentile) + options.top_v_offset;
    threshold_v = std::max(0.0, std::min(255.0, threshold_v));
  }
  if (v_threshold != nullptr) {
    *v_threshold = threshold_v;
  }

  cv::Mat top_mask = cv::Mat::zeros(candidate_mask_roi.size(), CV_8UC1);
  for (int y = 0; y < hsv.rows; ++y) {
    for (int x = 0; x < hsv.cols; ++x) {
      if (candidate_mask_roi.at<unsigned char>(y, x) == 0) {
        continue;
      }
      const cv::Vec3b pixel = hsv.at<cv::Vec3b>(y, x);
      const double hue = pixel[0];
      const double sat = pixel[1];
      const double val = pixel[2];
      if (sat < options.top_s_min || sat > options.top_s_max) {
        continue;
      }
      if (!HueInRange(hue, options.top_h_min, options.top_h_max)) {
        continue;
      }
      const bool keep =
          options.top_face_method == TopFaceMethod::kRelative
              ? val <= threshold_v
              : (val >= options.top_v_min && val <= options.top_v_max);
      if (keep) {
        top_mask.at<unsigned char>(y, x) = 255;
      }
    }
  }

  ApplyMorphology(cv::MORPH_CLOSE, options.top_close_size, &top_mask);
  top_mask = FillHoles(top_mask);
  ApplyMorphology(cv::MORPH_OPEN, options.top_open_size, &top_mask);
  return top_mask;
}

bool CallYoloTopFaceMask(const cv::Mat& image_roi,
                         const cv::Mat& candidate_mask_roi,
                         const letbe::Target& target,
                         const Options& options,
                         cv::Mat* top_mask_roi) {
  if (top_mask_roi == nullptr || !ros::isInitialized() ||
      !ros::service::exists(options.yolo_service_name, false)) {
    return false;
  }
  letbe::RefineTopFace service;
  cv_bridge::CvImage image_message;
  image_message.encoding = sensor_msgs::image_encodings::BGR8;
  image_message.image = image_roi;
  image_message.toImageMsg(service.request.image_roi);
  cv_bridge::CvImage mask_message;
  mask_message.encoding = sensor_msgs::image_encodings::MONO8;
  mask_message.image = candidate_mask_roi;
  mask_message.toImageMsg(service.request.candidate_mask_roi);
  service.request.coarse_width = target.rect.size.width;
  service.request.coarse_height = target.rect.size.height;
  service.request.coarse_angle_deg = target.rect.angle;
  service.request.color = static_cast<int>(target.color);
  service.request.model_path = options.yolo_model_path;
  service.request.imgsz = options.yolo_imgsz;
  service.request.conf = options.yolo_conf;
  if (!ros::service::call(options.yolo_service_name, service) ||
      !service.response.success) {
    return false;
  }
  try {
    *top_mask_roi = cv_bridge::toCvCopy(
                        service.response.mask_roi,
                        sensor_msgs::image_encodings::MONO8)
                        ->image;
  } catch (const cv_bridge::Exception&) {
    return false;
  }
  if (top_mask_roi->empty() ||
      top_mask_roi->size() != candidate_mask_roi.size()) {
    return false;
  }
  cv::threshold(*top_mask_roi, *top_mask_roi, 0, 255, cv::THRESH_BINARY);
  cv::bitwise_and(*top_mask_roi, candidate_mask_roi, *top_mask_roi);
  return cv::countNonZero(*top_mask_roi) > 0;
}

bool RefineTopFace(const cv::Mat& image,
                   const cv::Mat& formal_mask,
                   const letbe::Target& target,
                   const Options& options,
                   cv::Mat* top_mask_full,
                   Detection* detection) {
  if (detection == nullptr) {
    return false;
  }
  const int expand_px = options.top_face_backend == TopFaceBackend::kYolo
                            ? options.yolo_roi_expand_px
                            : options.roi_expand;
  const cv::Rect roi = ExpandedBoundingRect(target.rect, expand_px, image.size());
  if (roi.empty()) {
    return false;
  }

  const cv::Mat candidate_mask_roi = BuildCandidateMaskRoi(formal_mask, target.rect, roi);
  double v_threshold = -1.0;
  cv::Mat top_mask_roi;
  if (options.top_face_backend == TopFaceBackend::kYolo) {
    if (!CallYoloTopFaceMask(image(roi), candidate_mask_roi, target, options,
                             &top_mask_roi) &&
        !options.yolo_fallback_to_hsv) {
      return false;
    }
  }
  if (top_mask_roi.empty()) {
    top_mask_roi =
        BuildTopFaceMaskRoi(image(roi), candidate_mask_roi, options, &v_threshold);
  }

  if (top_mask_full != nullptr && !top_mask_full->empty()) {
    cv::Mat destination = (*top_mask_full)(roi);
    cv::bitwise_or(destination, top_mask_roi, destination);
  }

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(top_mask_roi.clone(), contours, cv::RETR_EXTERNAL,
                   cv::CHAIN_APPROX_SIMPLE);

  const double coarse_area =
      std::max(1.0, static_cast<double>(target.rect.size.area()));
  int best_index = -1;
  double best_area = 0.0;
  for (std::size_t i = 0; i < contours.size(); ++i) {
    const double area = std::abs(cv::contourArea(contours[i]));
    if (area <= 1.0 || area <= best_area) {
      continue;
    }
    std::vector<cv::Point> full_contour = contours[i];
    for (cv::Point& point : full_contour) {
      point.x += roi.x;
      point.y += roi.y;
    }
    const cv::RotatedRect rect = cv::minAreaRect(full_contour);
    if (rect.size.width <= 1e-6 || rect.size.height <= 1e-6) {
      continue;
    }
    const double ratio = std::max(rect.size.width, rect.size.height) /
                         std::min(rect.size.width, rect.size.height);
    const double area_ratio = area / coarse_area;
    if (ratio < options.top_ratio_min || ratio > options.top_ratio_max) {
      continue;
    }
    if (area_ratio < options.top_area_ratio_min ||
        area_ratio > options.top_area_ratio_max) {
      continue;
    }
    best_index = static_cast<int>(i);
    best_area = area;
  }

  if (best_index < 0) {
    return false;
  }

  std::vector<cv::Point> best_contour = contours[static_cast<std::size_t>(best_index)];
  for (cv::Point& point : best_contour) {
    point.x += roi.x;
    point.y += roi.y;
  }
  const cv::RotatedRect top_rect = cv::minAreaRect(best_contour);
  const std::vector<cv::Point2f> top_corners =
      CornersFromContour(best_contour, top_rect, options.top_approx_epsilon_ratio);
  cv::Point2d center = DiagonalIntersection(top_corners);
  if (!std::isfinite(center.x) || !std::isfinite(center.y)) {
    center = top_rect.center;
  }

  detection->center = center;
  detection->top_rect = top_rect;
  detection->top_corners = top_corners;
  detection->top_area = best_area;
  detection->top_area_ratio = best_area / coarse_area;
  detection->top_v_threshold = v_threshold;
  detection->refined = true;
  return true;
}

std::vector<Detection> ExtractOrangeSquareCenters(const cv::Mat& image,
                                                  const cv::Mat& mask,
                                                  const letbe::VisionConfig& config,
                                                  const Options& options,
                                                  cv::Mat* top_mask_full) {
  letbe::TargetDetector detector(config);
  const std::map<letbe::PieceColor, std::vector<letbe::Target>> targets_by_color =
      detector.Detect(mask, nullptr);

  std::vector<Detection> detections;
  const auto it = targets_by_color.find(letbe::PieceColor::ORANGE);
  if (it == targets_by_color.end()) {
    return detections;
  }

  for (const letbe::Target& target : it->second) {
    const double width = target.rect.size.width;
    const double height = target.rect.size.height;
    if (width <= 1e-6 || height <= 1e-6) {
      continue;
    }

    Detection detection;
    detection.center = target.rect.center;
    detection.formal_pick_point = target.pick_point;
    detection.coarse_corners = OrderedRectCorners(target.rect);
    detection.top_corners = detection.coarse_corners;
    detection.coarse_rect = target.rect;
    detection.top_rect = target.rect;
    detection.coarse_area = width * height;
    detection.top_area = detection.coarse_area;
    detection.top_area_ratio = 1.0;
    detection.ratio = std::max(width, height) / std::min(width, height);

    if (options.center_mode == CenterMode::kTopFace) {
      const bool refined =
          RefineTopFace(image, mask, target, options, top_mask_full, &detection);
      if (!refined && !options.fallback_to_rect) {
        continue;
      }
      if (!refined) {
        detection.used_rect_fallback = true;
      }
    }

    detections.push_back(std::move(detection));
  }

  return detections;
}

double Median(std::vector<double> values) {
  if (values.empty()) {
    return 0.0;
  }
  std::sort(values.begin(), values.end());
  const std::size_t mid = values.size() / 2;
  if (values.size() % 2 == 1) {
    return values[mid];
  }
  return 0.5 * (values[mid - 1] + values[mid]);
}

std::vector<Detection> SortDetectionsRowMajor(std::vector<Detection> detections,
                                              const Options& options) {
  if (detections.empty()) {
    return detections;
  }

  std::vector<double> short_sides;
  short_sides.reserve(detections.size());
  for (const Detection& detection : detections) {
    short_sides.push_back(std::min(detection.coarse_rect.size.width,
                                   detection.coarse_rect.size.height));
  }
  const double row_tolerance =
      std::max(20.0, Median(short_sides) * options.row_tolerance_ratio);

  std::sort(detections.begin(), detections.end(), [](const Detection& lhs,
                                                     const Detection& rhs) {
    return lhs.center.y < rhs.center.y;
  });

  std::vector<std::vector<Detection>> rows;
  for (const Detection& detection : detections) {
    if (rows.empty()) {
      rows.push_back({detection});
      continue;
    }
    double mean_y = 0.0;
    for (const Detection& existing : rows.back()) {
      mean_y += existing.center.y;
    }
    mean_y /= static_cast<double>(rows.back().size());
    if (std::abs(detection.center.y - mean_y) > row_tolerance) {
      rows.push_back({detection});
    } else {
      rows.back().push_back(detection);
    }
  }

  for (auto& row : rows) {
    std::sort(row.begin(), row.end(), [](const Detection& lhs, const Detection& rhs) {
      return lhs.center.x < rhs.center.x;
    });
  }

  std::vector<Detection> sorted;
  for (const auto& row : rows) {
    sorted.insert(sorted.end(), row.begin(), row.end());
  }
  if (options.max_count > 0 && static_cast<int>(sorted.size()) > options.max_count) {
    sorted.resize(static_cast<std::size_t>(options.max_count));
  }
  return sorted;
}

std::string MakeLabel(const std::string& prefix, int index) {
  std::ostringstream stream;
  stream << prefix << std::setw(2) << std::setfill('0') << index;
  return stream.str();
}

void AssignLabels(std::vector<Detection>* detections, const Options& options) {
  if (detections == nullptr) {
    return;
  }
  for (std::size_t i = 0; i < detections->size(); ++i) {
    (*detections)[i].label =
        MakeLabel(options.label_prefix, options.start_index + static_cast<int>(i));
  }
}

bool UpdateCsv(const std::vector<Detection>& detections,
               const std::filesystem::path& csv_path) {
  std::vector<letbe::bd::CalibrationPairRow> rows =
      letbe::bd::LoadCalibrationRows(csv_path);
  for (const Detection& detection : detections) {
    letbe::bd::CalibrationPairRow* row =
        letbe::bd::FindOrCreateCalibrationRow(&rows, detection.label);
    if (row == nullptr) {
      return false;
    }
    row->pixel_x = detection.center.x;
    row->pixel_y = detection.center.y;
  }
  return letbe::bd::SaveCalibrationRows(csv_path, rows);
}

[[maybe_unused]] void PrintDetections(const std::vector<Detection>& detections) {
  std::cout << std::fixed << std::setprecision(3);
  std::cout << "label,pixel_x,pixel_y,coarse_area,top_area,top_area_ratio,"
               "ratio,top_v_threshold,refined,fallback,formal_pick_x,formal_pick_y\n";
  for (const Detection& detection : detections) {
    std::cout << detection.label << "," << detection.center.x << ","
              << detection.center.y << "," << detection.coarse_area << ","
              << detection.top_area << "," << detection.top_area_ratio << ","
              << detection.ratio << "," << detection.top_v_threshold << ","
              << (detection.refined ? 1 : 0) << ","
              << (detection.used_rect_fallback ? 1 : 0) << ","
              << detection.formal_pick_point.x << "," << detection.formal_pick_point.y
              << "\n";
  }
}

void DrawCorners(cv::Mat* image,
                 const std::vector<cv::Point2f>& corners,
                 const cv::Scalar& color,
                 int thickness) {
  if (image == nullptr || image->empty() || corners.size() != 4) {
    return;
  }
  for (int i = 0; i < 4; ++i) {
    const cv::Point p0(cvRound(corners[static_cast<std::size_t>(i)].x),
                       cvRound(corners[static_cast<std::size_t>(i)].y));
    const cv::Point p1(
        cvRound(corners[static_cast<std::size_t>((i + 1) % 4)].x),
        cvRound(corners[static_cast<std::size_t>((i + 1) % 4)].y));
    cv::line(*image, p0, p1, color, thickness, cv::LINE_AA);
  }
}

void DrawDebug(cv::Mat* image, const std::vector<Detection>& detections) {
  if (image == nullptr || image->empty()) {
    return;
  }
  for (const Detection& detection : detections) {
    // The pick-square recognition image deliberately shows only two things per
    // square: the refined frame and a small red dot at the true center.  All
    // diagonals, the coarse overlay, the cross marker, labels and the formal
    // pick ring are removed so the operator sees exactly where the pick point
    // lands.
    const std::vector<cv::Point2f>& frame =
        detection.refined ? detection.top_corners : detection.coarse_corners;
    if (frame.size() == 4) {
      DrawCorners(image, frame, cv::Scalar(255, 255, 0), 2);
    }
    const cv::Point center(cvRound(detection.center.x),
                           cvRound(detection.center.y));
    cv::circle(*image, center, 2, cv::Scalar(0, 0, 255), -1, cv::LINE_AA);
  }
}

[[maybe_unused]] bool WriteImage(const std::filesystem::path& path, const cv::Mat& image) {
  if (path.empty()) {
    return true;
  }
  const std::filesystem::path parent =
      path.parent_path().empty() ? std::filesystem::current_path() : path.parent_path();
  std::filesystem::create_directories(parent);
  return cv::imwrite(path.string(), image);
}

}  // namespace

namespace letbe {
namespace calibration {
namespace {

Options ToInternalOptions(const PickExtractorOptions& public_options) {
  Options options;
  options.label_prefix = public_options.label_prefix;
  options.start_index = public_options.start_index;
  options.max_count = public_options.max_count;
  options.expected_count = public_options.expected_count;
  options.use_kmeans = public_options.use_kmeans;
  options.kmeans_clusters = public_options.kmeans_clusters;
  options.kmeans_attempts = public_options.kmeans_attempts;
  options.erode_kernel_size = public_options.erode_kernel_size;
  options.min_area = public_options.min_area;
  options.max_area = public_options.max_area;
  options.ratio_min = public_options.ratio_min;
  options.ratio_max = public_options.ratio_max;
  options.row_tolerance_ratio = public_options.row_tolerance_ratio;
  options.center_mode =
      public_options.top_face_refine_enabled ? CenterMode::kTopFace : CenterMode::kRect;
  options.top_face_backend =
      public_options.top_face_backend == PickTopFaceBackend::kYolo
          ? TopFaceBackend::kYolo
          : TopFaceBackend::kHsv;
  options.top_face_method =
      public_options.top_face_method == PickTopFaceMethod::kAbsolute
          ? TopFaceMethod::kAbsolute
          : TopFaceMethod::kRelative;
  options.fallback_to_rect = public_options.fallback_to_rect;
  options.yolo_model_path = public_options.yolo_model_path;
  options.yolo_service_name = public_options.yolo_service_name;
  options.yolo_imgsz = public_options.yolo_imgsz;
  options.yolo_conf = public_options.yolo_conf;
  options.yolo_roi_expand_px = public_options.yolo_roi_expand_px;
  options.yolo_fallback_to_hsv = public_options.yolo_fallback_to_hsv;
  options.roi_expand = public_options.roi_expand;
  options.top_v_percentile = public_options.top_v_percentile;
  options.top_v_offset = public_options.top_v_offset;
  options.top_v_min = public_options.top_v_min;
  options.top_v_max = public_options.top_v_max;
  options.top_s_min = public_options.top_s_min;
  options.top_s_max = public_options.top_s_max;
  options.top_h_min = public_options.top_h_min;
  options.top_h_max = public_options.top_h_max;
  options.top_open_size = public_options.top_open_size;
  options.top_close_size = public_options.top_close_size;
  options.top_area_ratio_min = public_options.top_area_ratio_min;
  options.top_area_ratio_max = public_options.top_area_ratio_max;
  options.top_ratio_min = public_options.top_ratio_min;
  options.top_ratio_max = public_options.top_ratio_max;
  return options;
}

PickDetection ToPublicDetection(const Detection& detection) {
  PickDetection public_detection;
  public_detection.label = detection.label;
  public_detection.center = detection.center;
  public_detection.formal_pick_point = detection.formal_pick_point;
  public_detection.coarse_area = detection.coarse_area;
  public_detection.top_area = detection.top_area;
  public_detection.top_area_ratio = detection.top_area_ratio;
  public_detection.ratio = detection.ratio;
  public_detection.top_v_threshold = detection.top_v_threshold;
  public_detection.refined = detection.refined;
  public_detection.used_rect_fallback = detection.used_rect_fallback;
  public_detection.coarse_corners = detection.coarse_corners;
  public_detection.top_corners = detection.top_corners;
  return public_detection;
}

}  // namespace

bool ExtractPickSquares(const cv::Mat& bgr_image,
                        const PickExtractorOptions& public_options,
                        PickExtractionResult* result,
                        std::string* error) {
  if (result == nullptr) {
    if (error != nullptr) {
      *error = "result output is null";
    }
    return false;
  }
  if (bgr_image.empty()) {
    if (error != nullptr) {
      *error = "input image is empty";
    }
    return false;
  }

  const Options options = ToInternalOptions(public_options);
  const letbe::AppConfig config = BuildAppConfig(options);
  const letbe::VisionPipeline pipeline(config);
  cv::Mat mask = pipeline.BuildBinaryMask(bgr_image);
  cv::Mat top_mask = cv::Mat::zeros(mask.size(), CV_8UC1);

  std::vector<Detection> detections =
      ExtractOrangeSquareCenters(bgr_image, mask, config.vision, options, &top_mask);
  detections = SortDetectionsRowMajor(std::move(detections), options);
  AssignLabels(&detections, options);

  PickExtractionResult output;
  output.formal_mask = mask;
  output.top_mask = top_mask;
  output.debug_image = bgr_image.clone();
  DrawDebug(&output.debug_image, detections);
  output.detections.reserve(detections.size());
  for (const Detection& detection : detections) {
    output.detections.push_back(ToPublicDetection(detection));
  }

  if (output.detections.empty()) {
    output.warning = "no ORANGE square centers detected";
  } else if (options.expected_count > 0 &&
             static_cast<int>(output.detections.size()) != options.expected_count) {
    std::ostringstream warning;
    warning << "detected " << output.detections.size() << " squares, expected "
            << options.expected_count;
    output.warning = warning.str();
  }

  *result = output;
  return true;
}

bool SavePickExtractionToCsv(const std::filesystem::path& csv_path,
                             const PickExtractionResult& result,
                             std::string* error) {
  if (csv_path.empty()) {
    if (error != nullptr) {
      *error = "csv path is empty";
    }
    return false;
  }

  std::vector<Detection> detections;
  detections.reserve(result.detections.size());
  for (const PickDetection& public_detection : result.detections) {
    Detection detection;
    detection.label = public_detection.label;
    detection.center = public_detection.center;
    detections.push_back(detection);
  }
  if (!UpdateCsv(detections, csv_path)) {
    if (error != nullptr) {
      *error = "failed to update csv: " + csv_path.string();
    }
    return false;
  }
  return true;
}

}  // namespace calibration
}  // namespace letbe

#ifndef LETBE_PICK_SQUARE_EXTRACTOR_LIBRARY_ONLY
int main(int argc, char** argv) {
  Options options;
  if (!ParseArgs(argc, argv, &options)) {
    PrintUsage(argc > 0 ? std::filesystem::path(argv[0]) : std::filesystem::path{});
    return 1;
  }

  const cv::Mat image = cv::imread(options.image_path.string(), cv::IMREAD_COLOR);
  if (image.empty()) {
    std::cerr << "failed to load image: " << options.image_path << "\n";
    return 1;
  }

  const letbe::AppConfig config = BuildAppConfig(options);
  const letbe::VisionPipeline pipeline(config);
  const cv::Mat mask = pipeline.BuildBinaryMask(image);
  cv::Mat top_mask = cv::Mat::zeros(mask.size(), CV_8UC1);

  std::vector<Detection> detections =
      ExtractOrangeSquareCenters(image, mask, config.vision, options, &top_mask);
  detections = SortDetectionsRowMajor(std::move(detections), options);
  AssignLabels(&detections, options);

  if (detections.empty()) {
    std::cerr << "[bd_square_center_extract] no ORANGE square centers detected\n";
  }
  if (options.expected_count > 0 &&
      static_cast<int>(detections.size()) != options.expected_count) {
    std::cerr << "[bd_square_center_extract] warning: detected "
              << detections.size() << " squares, expected "
              << options.expected_count << "\n";
  }

  PrintDetections(detections);

  if (!options.csv_path.empty()) {
    if (!UpdateCsv(detections, options.csv_path)) {
      std::cerr << "failed to update csv: " << options.csv_path << "\n";
      return 1;
    }
    std::cout << "[bd_square_center_extract] updated csv=" << options.csv_path
              << " count=" << detections.size() << "\n";
  }

  cv::Mat debug = image.clone();
  DrawDebug(&debug, detections);
  if (!WriteImage(options.debug_output_path, debug)) {
    std::cerr << "failed to write debug image: " << options.debug_output_path << "\n";
    return 1;
  }
  if (!WriteImage(options.mask_output_path, mask)) {
    std::cerr << "failed to write mask image: " << options.mask_output_path << "\n";
    return 1;
  }
  if (!WriteImage(options.top_mask_output_path, top_mask)) {
    std::cerr << "failed to write top-face mask image: "
              << options.top_mask_output_path << "\n";
    return 1;
  }

  return detections.empty() ? 2 : 0;
}
#endif
