#include "letbe/top_face_refiner.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <cv_bridge/cv_bridge.h>
#include <ros/ros.h>
#include <sensor_msgs/image_encodings.h>

#include "letbe/RefineTopFace.h"

namespace letbe {
namespace {

constexpr double kPi = 3.14159265358979323846;

bool IsManagedColor(PieceColor color) {
  const std::vector<PieceColor>& colors = ManagedPieceColors();
  return std::find(colors.begin(), colors.end(), color) != colors.end();
}

bool IsFiniteRect(const cv::RotatedRect& rect) {
  return std::isfinite(rect.center.x) && std::isfinite(rect.center.y) &&
         std::isfinite(rect.size.width) && std::isfinite(rect.size.height) &&
         std::isfinite(rect.angle) && rect.size.width > 0.0f &&
         rect.size.height > 0.0f;
}

bool ExpandedBoundingRect(const cv::RotatedRect& rect, int expand_px,
                          cv::Rect* expanded) {
  if (expanded == nullptr || expand_px < 0) {
    return false;
  }
  cv::Point2f corners[4];
  rect.points(corners);
  const std::vector<cv::Point2f> points(corners, corners + 4);
  const cv::Rect base = cv::boundingRect(points);

  // cv::Rect stores signed ints. Perform every expansion operation in a wider
  // type, then narrow only after checking the complete rectangle. This keeps
  // this helper safe even if it is called independently of config validation.
  const std::int64_t expansion = static_cast<std::int64_t>(expand_px);
  const std::int64_t x = static_cast<std::int64_t>(base.x) - expansion;
  const std::int64_t y = static_cast<std::int64_t>(base.y) - expansion;
  const std::int64_t width = static_cast<std::int64_t>(base.width) +
                             2 * expansion;
  const std::int64_t height = static_cast<std::int64_t>(base.height) +
                              2 * expansion;
  const std::int64_t right = x + width;
  const std::int64_t bottom = y + height;
  const std::int64_t int_min = std::numeric_limits<int>::min();
  const std::int64_t int_max = std::numeric_limits<int>::max();
  if (x < int_min || x > int_max || y < int_min || y > int_max ||
      width <= 0 || width > int_max || height <= 0 || height > int_max ||
      right < int_min || right > int_max ||
      bottom < int_min || bottom > int_max) {
    return false;
  }

  *expanded = cv::Rect(static_cast<int>(x), static_cast<int>(y),
                       static_cast<int>(width), static_cast<int>(height));
  return true;
}

cv::Mat BuildRotatedRectMask(const cv::Size& size,
                             const cv::RotatedRect& rect,
                             const cv::Rect& roi) {
  cv::Mat mask = cv::Mat::zeros(size, CV_8UC1);
  cv::Point2f corners[4];
  rect.points(corners);
  std::vector<cv::Point> polygon;
  polygon.reserve(4);
  for (const cv::Point2f& corner : corners) {
    polygon.emplace_back(cvRound(corner.x) - roi.x,
                         cvRound(corner.y) - roi.y);
  }
  cv::fillConvexPoly(mask, polygon, cv::Scalar(255), cv::LINE_8);
  return mask;
}

void ApplyMorphology(int operation, int kernel_size, cv::Mat* mask) {
  if (mask == nullptr || mask->empty() || kernel_size <= 1) {
    return;
  }
  const cv::Mat kernel = cv::getStructuringElement(
      cv::MORPH_RECT, cv::Size(kernel_size, kernel_size));
  cv::morphologyEx(*mask, *mask, operation, kernel);
}

cv::Mat FillHoles(const cv::Mat& input) {
  if (input.empty()) {
    return input.clone();
  }
  cv::Mat flood;
  cv::copyMakeBorder(input, flood, 1, 1, 1, 1, cv::BORDER_CONSTANT,
                     cv::Scalar(0));
  cv::floodFill(flood, cv::Point(0, 0), cv::Scalar(255));
  const cv::Mat flood_without_border =
      flood(cv::Rect(1, 1, input.cols, input.rows));
  cv::Mat flood_inverse;
  cv::bitwise_not(flood_without_border, flood_inverse);
  cv::Mat filled;
  cv::bitwise_or(input, flood_inverse, filled);
  return filled;
}

double HueDistance(double lhs, double rhs) {
  const double direct = std::abs(lhs - rhs);
  return std::min(direct, 180.0 - direct);
}

bool IsInsideDominantCandidateEnvelope(const cv::Mat& candidate_mask,
                                       const cv::Point2f& roi_point) {
  cv::Mat labels;
  cv::Mat stats;
  cv::Mat centroids;
  const int component_count = cv::connectedComponentsWithStats(
      candidate_mask, labels, stats, centroids, 8, CV_32S);
  if (component_count <= 1) {
    return false;
  }

  int dominant_label = 1;
  for (int label = 2; label < component_count; ++label) {
    if (stats.at<int>(label, cv::CC_STAT_AREA) >
        stats.at<int>(dominant_label, cv::CC_STAT_AREA)) {
      dominant_label = label;
    }
  }

  cv::Mat dominant_component;
  cv::compare(labels, dominant_label, dominant_component, cv::CMP_EQ);
  std::vector<cv::Point> component_points;
  cv::findNonZero(dominant_component, component_points);
  if (component_points.empty()) {
    return false;
  }

  std::vector<cv::Point> envelope;
  cv::convexHull(component_points, envelope);
  return cv::pointPolygonTest(envelope, roi_point, false) >= 0.0;
}

cv::RotatedRect BoundingRectAlignedToReference(
    const std::vector<cv::Point2f>& points,
    const cv::RotatedRect& reference) {
  const double angle_rad = reference.angle * kPi / 180.0;
  const cv::Point2d width_axis(std::cos(angle_rad), std::sin(angle_rad));
  const cv::Point2d height_axis(-width_axis.y, width_axis.x);

  double min_width = std::numeric_limits<double>::infinity();
  double max_width = -std::numeric_limits<double>::infinity();
  double min_height = std::numeric_limits<double>::infinity();
  double max_height = -std::numeric_limits<double>::infinity();
  for (const cv::Point2f& point : points) {
    const cv::Point2d value(point.x, point.y);
    const double width = value.dot(width_axis);
    const double height = value.dot(height_axis);
    min_width = std::min(min_width, width);
    max_width = std::max(max_width, width);
    min_height = std::min(min_height, height);
    max_height = std::max(max_height, height);
  }

  const double center_width = 0.5 * (min_width + max_width);
  const double center_height = 0.5 * (min_height + max_height);
  const cv::Point2d center =
      center_width * width_axis + center_height * height_axis;
  return cv::RotatedRect(
      cv::Point2f(static_cast<float>(center.x),
                  static_cast<float>(center.y)),
      cv::Size2f(static_cast<float>(max_width - min_width),
                 static_cast<float>(max_height - min_height)),
      reference.angle);
}

}  // namespace

const char* ToCString(TopFaceFailureCode code) {
  switch (code) {
    case TopFaceFailureCode::kNone:
      return "NONE";
    case TopFaceFailureCode::kNotAttempted:
      return "NOT_ATTEMPTED";
    case TopFaceFailureCode::kDisabled:
      return "DISABLED";
    case TopFaceFailureCode::kInvalidInput:
      return "INVALID_INPUT";
    case TopFaceFailureCode::kRoiClipped:
      return "ROI_CLIPPED";
    case TopFaceFailureCode::kCandidateTooSmall:
      return "CANDIDATE_TOO_SMALL";
    case TopFaceFailureCode::kHsvPeakTooSmall:
      return "HSV_PEAK_TOO_SMALL";
    case TopFaceFailureCode::kHsvMaskEmpty:
      return "HSV_MASK_EMPTY";
    case TopFaceFailureCode::kMultipleComponents:
      return "MULTIPLE_COMPONENTS";
    case TopFaceFailureCode::kAreaRatioInvalid:
      return "AREA_RATIO_INVALID";
    case TopFaceFailureCode::kShapeRatioInvalid:
      return "SHAPE_RATIO_INVALID";
    case TopFaceFailureCode::kCenterShiftInvalid:
      return "CENTER_SHIFT_INVALID";
    case TopFaceFailureCode::kYoloServiceUnavailable:
      return "YOLO_SERVICE_UNAVAILABLE";
    case TopFaceFailureCode::kYoloMaskEmpty:
      return "YOLO_MASK_EMPTY";
    case TopFaceFailureCode::kCodeDecodeFailed:
      return "CODE_DECODE_FAILED";
    case TopFaceFailureCode::kCodeMismatch:
      return "CODE_MISMATCH";
  }
  return "INVALID_INPUT";
}

TopFaceRefiner::TopFaceRefiner(const VisionConfig& config) : config_(config) {}

TopFaceRefinement TopFaceRefiner::RefineWithYolo(
    const cv::Mat& source_image, const cv::Mat& binary_mask,
    const cv::RotatedRect& coarse_rect, PieceColor color) const {
  TopFaceRefinement result;
  result.attempted = true;
  const auto fail = [&](TopFaceFailureCode code, const std::string& detail) {
    result.success = false;
    result.failure_code = code;
    result.failure_detail = detail;
    return result;
  };

  cv::Rect requested_roi;
  if (!ExpandedBoundingRect(coarse_rect,
                            config_.top_face_refine.yolo.roi_expand_px,
                            &requested_roi)) {
    return fail(TopFaceFailureCode::kInvalidInput,
                "expanded YOLO ROI exceeds OpenCV integer geometry limits");
  }
  const cv::Rect image_bounds(0, 0, source_image.cols, source_image.rows);
  const cv::Rect clipped_roi = requested_roi & image_bounds;
  result.roi = clipped_roi;
  if (clipped_roi != requested_roi) {
    return fail(TopFaceFailureCode::kRoiClipped,
                "expanded YOLO coarse rectangle crosses the image boundary");
  }

  const cv::Mat coarse_mask =
      BuildRotatedRectMask(result.roi.size(), coarse_rect, result.roi);
  cv::Mat candidate_mask;
  cv::bitwise_and(binary_mask(result.roi), coarse_mask, candidate_mask);
  result.candidate_mask_roi = candidate_mask.clone();
  result.candidate_pixels = cv::countNonZero(candidate_mask);
  if (result.candidate_pixels <
      config_.top_face_refine.min_candidate_pixels) {
    return fail(TopFaceFailureCode::kCandidateTooSmall,
                "YOLO candidate mask contains too few pixels");
  }

  const std::string& service_name =
      config_.top_face_refine.yolo.service_name;
  if (!ros::isInitialized() || !ros::service::exists(service_name, false)) {
    return fail(TopFaceFailureCode::kYoloServiceUnavailable,
                "YOLO top-face service is not available: " + service_name);
  }

  letbe::RefineTopFace service;
  cv_bridge::CvImage image_message;
  image_message.encoding = sensor_msgs::image_encodings::BGR8;
  image_message.image = source_image(result.roi);
  image_message.toImageMsg(service.request.image_roi);
  cv_bridge::CvImage mask_message;
  mask_message.encoding = sensor_msgs::image_encodings::MONO8;
  mask_message.image = candidate_mask;
  mask_message.toImageMsg(service.request.candidate_mask_roi);
  service.request.coarse_width = coarse_rect.size.width;
  service.request.coarse_height = coarse_rect.size.height;
  service.request.coarse_angle_deg = coarse_rect.angle;
  service.request.color = static_cast<int>(color);
  service.request.model_path = config_.top_face_refine.yolo.model_path;
  service.request.imgsz = config_.top_face_refine.yolo.imgsz;
  service.request.conf = config_.top_face_refine.yolo.conf;

  if (!ros::service::call(service_name, service)) {
    return fail(TopFaceFailureCode::kYoloServiceUnavailable,
                "YOLO top-face service call failed: " + service_name);
  }
  if (!service.response.success) {
    return fail(TopFaceFailureCode::kYoloMaskEmpty,
                service.response.error_code + ": " + service.response.message);
  }

  cv::Mat yolo_mask;
  try {
    yolo_mask = cv_bridge::toCvCopy(
                    service.response.mask_roi,
                    sensor_msgs::image_encodings::MONO8)
                    ->image;
  } catch (const cv_bridge::Exception& exception) {
    return fail(TopFaceFailureCode::kYoloMaskEmpty, exception.what());
  }
  if (yolo_mask.empty() || yolo_mask.size() != candidate_mask.size()) {
    return fail(TopFaceFailureCode::kYoloMaskEmpty,
                "YOLO returned an empty or mismatched mask");
  }
  cv::threshold(yolo_mask, yolo_mask, 0, 255, cv::THRESH_BINARY);
  cv::bitwise_and(yolo_mask, candidate_mask, yolo_mask);
  result.hsv_mask_roi = yolo_mask.clone();
  if (cv::countNonZero(yolo_mask) == 0) {
    return fail(TopFaceFailureCode::kYoloMaskEmpty,
                "YOLO mask has no overlap with the candidate region");
  }

  cv::Mat refined_mask = yolo_mask.clone();
  ApplyMorphology(cv::MORPH_CLOSE, config_.top_face_refine.close_kernel,
                  &refined_mask);
  refined_mask = FillHoles(refined_mask);
  ApplyMorphology(cv::MORPH_OPEN, config_.top_face_refine.open_kernel,
                  &refined_mask);
  cv::bitwise_and(refined_mask, candidate_mask, refined_mask);
  result.refined_mask_roi = refined_mask.clone();
  result.final_mask_pixels = cv::countNonZero(refined_mask);
  if (result.final_mask_pixels == 0) {
    return fail(TopFaceFailureCode::kYoloMaskEmpty,
                "YOLO mask is empty after morphology");
  }

  cv::Mat labels;
  cv::Mat stats;
  cv::Mat centroids;
  const int component_count = cv::connectedComponentsWithStats(
      refined_mask, labels, stats, centroids, 8, CV_32S);
  std::vector<std::pair<int, int>> components;
  for (int label = 1; label < component_count; ++label) {
    components.emplace_back(stats.at<int>(label, cv::CC_STAT_AREA), label);
  }
  std::sort(components.begin(), components.end(),
            [](const std::pair<int, int>& lhs,
               const std::pair<int, int>& rhs) {
              if (lhs.first != rhs.first) {
                return lhs.first > rhs.first;
              }
              return lhs.second < rhs.second;
            });
  if (components.empty()) {
    return fail(TopFaceFailureCode::kYoloMaskEmpty,
                "YOLO mask contains no foreground component");
  }
  result.largest_component_pixels = components.front().first;
  if (components.size() > 1) {
    result.second_component_pixels = components[1].first;
  }
  result.largest_component_ratio =
      result.largest_component_pixels /
      static_cast<double>(result.final_mask_pixels);
  result.second_component_ratio =
      result.second_component_pixels /
      static_cast<double>(result.largest_component_pixels);
  if (result.largest_component_ratio <
          config_.top_face_refine.min_largest_component_ratio ||
      result.second_component_ratio >
          config_.top_face_refine.max_second_component_ratio) {
    return fail(TopFaceFailureCode::kMultipleComponents,
                "YOLO mask is not dominated by one connected component");
  }

  cv::Mat largest_component;
  cv::compare(labels, components.front().second, largest_component,
              cv::CMP_EQ);
  result.refined_mask_roi = largest_component.clone();
  std::vector<cv::Point> roi_points;
  cv::findNonZero(largest_component, roi_points);
  std::vector<cv::Point2f> image_points;
  image_points.reserve(roi_points.size());
  for (const cv::Point& point : roi_points) {
    image_points.emplace_back(static_cast<float>(point.x + result.roi.x),
                              static_cast<float>(point.y + result.roi.y));
  }
  if (color != PieceColor::ORANGE && color != PieceColor::RED) {
    result.refined_rect =
        BoundingRectAlignedToReference(image_points, coarse_rect);
  } else {
    result.refined_rect = cv::minAreaRect(image_points);
  }

  const double coarse_area =
      std::max(1.0, static_cast<double>(coarse_rect.size.area()));
  result.area_ratio = result.refined_rect.size.area() / coarse_area;
  double area_min = config_.top_face_refine.coded_area_ratio_min;
  double area_max = config_.top_face_refine.coded_area_ratio_max;
  double shape_min = config_.top_face_refine.coded_shape_ratio_min;
  double shape_max = config_.top_face_refine.coded_shape_ratio_max;
  if (color == PieceColor::ORANGE) {
    area_min = config_.top_face_refine.square_area_ratio_min;
    area_max = config_.top_face_refine.square_area_ratio_max;
    shape_min = config_.square_ratio_min;
    shape_max = config_.square_ratio_max;
  } else if (color == PieceColor::RED) {
    area_min = config_.top_face_refine.line_area_ratio_min;
    area_max = config_.top_face_refine.line_area_ratio_max;
    shape_min = config_.line_ratio_min;
    shape_max = config_.line_ratio_max;
  }
  if (result.area_ratio < area_min || result.area_ratio > area_max) {
    return fail(TopFaceFailureCode::kAreaRatioInvalid,
                "YOLO refined-to-coarse area ratio is outside the color profile");
  }
  const double refined_short_side =
      std::min(result.refined_rect.size.width, result.refined_rect.size.height);
  const double refined_long_side =
      std::max(result.refined_rect.size.width, result.refined_rect.size.height);
  if (refined_short_side <= 1e-6) {
    return fail(TopFaceFailureCode::kShapeRatioInvalid,
                "YOLO refined rectangle has an empty short side");
  }
  result.shape_ratio = refined_long_side / refined_short_side;
  if (result.shape_ratio < shape_min || result.shape_ratio > shape_max) {
    return fail(TopFaceFailureCode::kShapeRatioInvalid,
                "YOLO refined rectangle shape ratio is outside the color profile");
  }
  const double short_side = std::max(
      1.0, static_cast<double>(
               std::min(coarse_rect.size.width, coarse_rect.size.height)));
  result.center_shift_px =
      cv::norm(result.refined_rect.center - coarse_rect.center);
  result.center_shift_short_side_ratio = result.center_shift_px / short_side;
  const cv::Point2f refined_center_roi(
      result.refined_rect.center.x - static_cast<float>(result.roi.x),
      result.refined_rect.center.y - static_cast<float>(result.roi.y));
  if (!IsInsideDominantCandidateEnvelope(candidate_mask,
                                         refined_center_roi)) {
    return fail(TopFaceFailureCode::kCenterShiftInvalid,
                "YOLO refined center lies outside the coarse candidate region");
  }
  if (result.center_shift_short_side_ratio >
      config_.top_face_refine.max_center_shift_short_side_ratio) {
    return fail(TopFaceFailureCode::kCenterShiftInvalid,
                "YOLO refined center shifted too far from the coarse center");
  }

  result.success = true;
  result.failure_code = TopFaceFailureCode::kNone;
  return result;
}

TopFaceRefinement TopFaceRefiner::Refine(
    const cv::Mat& source_image, const cv::Mat& binary_mask,
    const cv::RotatedRect& coarse_rect, PieceColor color) const {
  TopFaceRefinement result;
  result.attempted = true;
  const auto fail = [&](TopFaceFailureCode code, const std::string& detail) {
    result.success = false;
    result.failure_code = code;
    result.failure_detail = detail;
    return result;
  };

  if (!config_.top_face_refine.enabled) {
    return fail(TopFaceFailureCode::kDisabled,
                "top-face refinement is disabled");
  }

  std::string config_error;
  if (!ValidateTopFaceRefineConfig(config_.top_face_refine, &config_error)) {
    return fail(TopFaceFailureCode::kInvalidInput, config_error);
  }
  if (source_image.empty() || source_image.type() != CV_8UC3 ||
      binary_mask.empty() || binary_mask.type() != CV_8UC1 ||
      source_image.size() != binary_mask.size() || !IsManagedColor(color) ||
      !IsFiniteRect(coarse_rect)) {
    return fail(TopFaceFailureCode::kInvalidInput,
                "expected matching CV_8UC3 image, CV_8UC1 mask, managed color, "
                "and non-empty coarse rectangle");
  }

  if (config_.top_face_refine.method == TopFaceRefineMethod::kYolo) {
    TopFaceRefinement yolo_result =
        RefineWithYolo(source_image, binary_mask, coarse_rect, color);
    if (yolo_result.success ||
        !config_.top_face_refine.yolo.fallback_to_hsv) {
      return yolo_result;
    }
  }

  cv::Rect requested_roi;
  if (!ExpandedBoundingRect(coarse_rect,
                            config_.top_face_refine.roi_expand_px,
                            &requested_roi)) {
    return fail(TopFaceFailureCode::kInvalidInput,
                "expanded ROI exceeds OpenCV integer geometry limits");
  }
  const cv::Rect image_bounds(0, 0, source_image.cols, source_image.rows);
  const cv::Rect clipped_roi = requested_roi & image_bounds;
  result.roi = clipped_roi;
  if (clipped_roi != requested_roi) {
    return fail(TopFaceFailureCode::kRoiClipped,
                "expanded coarse rectangle crosses the image boundary");
  }

  const cv::Mat coarse_mask =
      BuildRotatedRectMask(result.roi.size(), coarse_rect, result.roi);
  cv::Mat candidate_mask;
  cv::bitwise_and(binary_mask(result.roi), coarse_mask, candidate_mask);
  result.candidate_mask_roi = candidate_mask.clone();
  result.candidate_pixels = cv::countNonZero(candidate_mask);
  if (result.candidate_pixels <
      config_.top_face_refine.min_candidate_pixels) {
    return fail(TopFaceFailureCode::kCandidateTooSmall,
                "candidate mask contains too few pixels");
  }

  cv::Mat hsv;
  cv::cvtColor(source_image(result.roi), hsv, cv::COLOR_BGR2HSV);
  const int h_bins = config_.top_face_refine.hist_h_bins;
  const int s_bins = config_.top_face_refine.hist_s_bins;
  const std::size_t h_bin_count = static_cast<std::size_t>(h_bins);
  const std::size_t s_bin_count = static_cast<std::size_t>(s_bins);
  if (h_bin_count >
      std::numeric_limits<std::size_t>::max() / s_bin_count) {
    return fail(TopFaceFailureCode::kInvalidInput,
                "HSV histogram dimensions overflow addressable storage");
  }
  const std::size_t histogram_size = h_bin_count * s_bin_count;
  std::vector<int> histogram(histogram_size, 0);
  for (int y = 0; y < hsv.rows; ++y) {
    for (int x = 0; x < hsv.cols; ++x) {
      if (candidate_mask.at<unsigned char>(y, x) == 0) {
        continue;
      }
      const cv::Vec3b pixel = hsv.at<cv::Vec3b>(y, x);
      if (pixel[2] >= config_.top_face_refine.highlight_v_max) {
        continue;
      }
      ++result.eligible_pixels;
      const int h_bin = std::min(h_bins - 1, pixel[0] * h_bins / 180);
      const int s_bin = std::min(s_bins - 1, pixel[1] * s_bins / 256);
      const std::size_t histogram_index =
          static_cast<std::size_t>(h_bin) * s_bin_count +
          static_cast<std::size_t>(s_bin);
      ++histogram[histogram_index];
    }
  }

  int peak_h_bin = 0;
  int peak_s_bin = 0;
  for (int h_bin = 0; h_bin < h_bins; ++h_bin) {
    for (int s_bin = 0; s_bin < s_bins; ++s_bin) {
      const std::size_t histogram_index =
          static_cast<std::size_t>(h_bin) * s_bin_count +
          static_cast<std::size_t>(s_bin);
      const int count = histogram[histogram_index];
      if (count > result.peak_pixels) {
        result.peak_pixels = count;
        peak_h_bin = h_bin;
        peak_s_bin = s_bin;
      }
    }
  }
  result.peak_ratio = result.peak_pixels /
                      static_cast<double>(result.candidate_pixels);
  if (result.peak_pixels < config_.top_face_refine.min_peak_pixels ||
      result.peak_ratio < config_.top_face_refine.min_peak_ratio) {
    return fail(TopFaceFailureCode::kHsvPeakTooSmall,
                "dominant HSV histogram bin has insufficient support");
  }

  double hue_sin_sum = 0.0;
  double hue_cos_sum = 0.0;
  double saturation_sum = 0.0;
  double value_sum = 0.0;
  int accumulated_peak_pixels = 0;
  for (int y = 0; y < hsv.rows; ++y) {
    for (int x = 0; x < hsv.cols; ++x) {
      if (candidate_mask.at<unsigned char>(y, x) == 0) {
        continue;
      }
      const cv::Vec3b pixel = hsv.at<cv::Vec3b>(y, x);
      if (pixel[2] >= config_.top_face_refine.highlight_v_max) {
        continue;
      }
      const int h_bin = std::min(h_bins - 1, pixel[0] * h_bins / 180);
      const int s_bin = std::min(s_bins - 1, pixel[1] * s_bins / 256);
      if (h_bin != peak_h_bin || s_bin != peak_s_bin) {
        continue;
      }
      const double angle = 2.0 * kPi * pixel[0] / 180.0;
      hue_sin_sum += std::sin(angle);
      hue_cos_sum += std::cos(angle);
      saturation_sum += pixel[1];
      value_sum += pixel[2];
      ++accumulated_peak_pixels;
    }
  }

  double hue_angle = std::atan2(hue_sin_sum, hue_cos_sum);
  if (hue_angle < 0.0) {
    hue_angle += 2.0 * kPi;
  }
  double dominant_hue = hue_angle * 180.0 / (2.0 * kPi);
  if (dominant_hue >= 180.0) {
    dominant_hue -= 180.0;
  }
  const double dominant_saturation =
      saturation_sum / static_cast<double>(accumulated_peak_pixels);
  const double dominant_value =
      value_sum / static_cast<double>(accumulated_peak_pixels);
  result.dominant_hsv =
      cv::Vec3d(dominant_hue, dominant_saturation, dominant_value);

  if (color == PieceColor::RED) {
    result.h_radius = config_.top_face_refine.red_h_radius;
    result.s_min = std::max(
        0, cvRound(dominant_saturation) - config_.top_face_refine.red_s_radius);
    result.s_max = std::min(
        255,
        cvRound(dominant_saturation) + config_.top_face_refine.red_s_radius);
  } else {
    result.h_radius = config_.top_face_refine.default_h_radius;
    result.s_min =
        std::max(0, cvRound(dominant_saturation) -
                        config_.top_face_refine.default_s_radius);
    result.s_max =
        std::min(255, cvRound(dominant_saturation) +
                          config_.top_face_refine.default_s_radius);
  }
  result.v_min = std::max(
      0, cvRound(dominant_value) - config_.top_face_refine.v_lower_radius);
  result.v_max = std::min(
      255, cvRound(dominant_value) + config_.top_face_refine.v_upper_radius);

  cv::Mat hsv_mask = cv::Mat::zeros(hsv.size(), CV_8UC1);
  for (int y = 0; y < hsv.rows; ++y) {
    for (int x = 0; x < hsv.cols; ++x) {
      if (candidate_mask.at<unsigned char>(y, x) == 0) {
        continue;
      }
      const cv::Vec3b pixel = hsv.at<cv::Vec3b>(y, x);
      if (HueDistance(pixel[0], dominant_hue) <= result.h_radius &&
          pixel[1] >= result.s_min && pixel[1] <= result.s_max &&
          pixel[2] >= result.v_min && pixel[2] <= result.v_max &&
          pixel[2] < config_.top_face_refine.highlight_v_max) {
        hsv_mask.at<unsigned char>(y, x) = 255;
      }
    }
  }
  result.hsv_mask_roi = hsv_mask.clone();
  if (cv::countNonZero(hsv_mask) == 0) {
    return fail(TopFaceFailureCode::kHsvMaskEmpty,
                "adaptive HSV mask is empty");
  }

  cv::Mat refined_mask = hsv_mask.clone();
  ApplyMorphology(cv::MORPH_CLOSE, config_.top_face_refine.close_kernel,
                  &refined_mask);
  refined_mask = FillHoles(refined_mask);
  ApplyMorphology(cv::MORPH_OPEN, config_.top_face_refine.open_kernel,
                  &refined_mask);
  cv::bitwise_and(refined_mask, candidate_mask, refined_mask);
  result.refined_mask_roi = refined_mask.clone();
  result.final_mask_pixels = cv::countNonZero(refined_mask);
  if (result.final_mask_pixels == 0) {
    return fail(TopFaceFailureCode::kHsvMaskEmpty,
                "adaptive HSV mask is empty after morphology");
  }

  cv::Mat labels;
  cv::Mat stats;
  cv::Mat centroids;
  const int component_count = cv::connectedComponentsWithStats(
      refined_mask, labels, stats, centroids, 8, CV_32S);
  std::vector<std::pair<int, int>> components;
  components.reserve(static_cast<std::size_t>(std::max(0, component_count - 1)));
  for (int label = 1; label < component_count; ++label) {
    components.emplace_back(stats.at<int>(label, cv::CC_STAT_AREA), label);
  }
  std::sort(components.begin(), components.end(),
            [](const std::pair<int, int>& lhs,
               const std::pair<int, int>& rhs) {
              if (lhs.first != rhs.first) {
                return lhs.first > rhs.first;
              }
              return lhs.second < rhs.second;
            });
  if (components.empty()) {
    return fail(TopFaceFailureCode::kHsvMaskEmpty,
                "adaptive HSV mask contains no foreground component");
  }

  result.largest_component_pixels = components.front().first;
  if (components.size() > 1) {
    result.second_component_pixels = components[1].first;
  }
  result.largest_component_ratio =
      result.largest_component_pixels /
      static_cast<double>(result.final_mask_pixels);
  result.second_component_ratio =
      result.second_component_pixels /
      static_cast<double>(result.largest_component_pixels);
  if (result.largest_component_ratio <
          config_.top_face_refine.min_largest_component_ratio ||
      result.second_component_ratio >
          config_.top_face_refine.max_second_component_ratio) {
    return fail(TopFaceFailureCode::kMultipleComponents,
                "HSV mask is not dominated by one connected component");
  }

  cv::Mat largest_component;
  cv::compare(labels, components.front().second, largest_component,
              cv::CMP_EQ);
  result.refined_mask_roi = largest_component.clone();
  std::vector<cv::Point> roi_points;
  cv::findNonZero(largest_component, roi_points);
  std::vector<cv::Point2f> image_points;
  image_points.reserve(roi_points.size());
  for (const cv::Point& point : roi_points) {
    image_points.emplace_back(static_cast<float>(point.x + result.roi.x),
                              static_cast<float>(point.y + result.roi.y));
  }
  // The five coded pieces are non-convex silhouettes.  Their minimum-area
  // rectangle can jump to a diagonal axis when only a few boundary pixels
  // change, which rotates the 2x3 code sampler and swaps identities.  Coarse
  // detection already supplies a stable block orientation, so retain that
  // orientation while letting HSV determine the top-face center and extents.
  if (color != PieceColor::ORANGE && color != PieceColor::RED) {
    result.refined_rect =
        BoundingRectAlignedToReference(image_points, coarse_rect);
  } else {
    result.refined_rect = cv::minAreaRect(image_points);
  }

  const double coarse_area =
      std::max(1.0, static_cast<double>(coarse_rect.size.area()));
  result.area_ratio = result.refined_rect.size.area() / coarse_area;
  double area_min = config_.top_face_refine.coded_area_ratio_min;
  double area_max = config_.top_face_refine.coded_area_ratio_max;
  double shape_min = config_.top_face_refine.coded_shape_ratio_min;
  double shape_max = config_.top_face_refine.coded_shape_ratio_max;
  if (color == PieceColor::ORANGE) {
    area_min = config_.top_face_refine.square_area_ratio_min;
    area_max = config_.top_face_refine.square_area_ratio_max;
    shape_min = config_.square_ratio_min;
    shape_max = config_.square_ratio_max;
  } else if (color == PieceColor::RED) {
    area_min = config_.top_face_refine.line_area_ratio_min;
    area_max = config_.top_face_refine.line_area_ratio_max;
    shape_min = config_.line_ratio_min;
    shape_max = config_.line_ratio_max;
  }
  if (result.area_ratio < area_min || result.area_ratio > area_max) {
    return fail(TopFaceFailureCode::kAreaRatioInvalid,
                "refined-to-coarse area ratio is outside the color profile");
  }

  const double refined_short_side =
      std::min(result.refined_rect.size.width, result.refined_rect.size.height);
  const double refined_long_side =
      std::max(result.refined_rect.size.width, result.refined_rect.size.height);
  if (refined_short_side <= 1e-6) {
    return fail(TopFaceFailureCode::kShapeRatioInvalid,
                "refined rectangle has an empty short side");
  }
  result.shape_ratio = refined_long_side / refined_short_side;
  if (result.shape_ratio < shape_min || result.shape_ratio > shape_max) {
    return fail(TopFaceFailureCode::kShapeRatioInvalid,
                "refined rectangle shape ratio is outside the color profile");
  }

  const double short_side = std::max(
      1.0, static_cast<double>(
               std::min(coarse_rect.size.width, coarse_rect.size.height)));
  result.center_shift_px =
      cv::norm(result.refined_rect.center - coarse_rect.center);
  result.center_shift_short_side_ratio = result.center_shift_px / short_side;
  const cv::Point2f refined_center_roi(
      result.refined_rect.center.x - static_cast<float>(result.roi.x),
      result.refined_rect.center.y - static_cast<float>(result.roi.y));
  if (!IsInsideDominantCandidateEnvelope(candidate_mask,
                                         refined_center_roi)) {
    return fail(TopFaceFailureCode::kCenterShiftInvalid,
                "refined center lies outside the coarse candidate region");
  }
  if (result.center_shift_short_side_ratio >
      config_.top_face_refine.max_center_shift_short_side_ratio) {
    return fail(TopFaceFailureCode::kCenterShiftInvalid,
                "refined center shifted too far from the coarse center");
  }

  result.success = true;
  result.failure_code = TopFaceFailureCode::kNone;
  result.failure_detail.clear();
  return result;
}

}  // namespace letbe
