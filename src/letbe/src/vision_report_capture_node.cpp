#include <algorithm>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <ros/ros.h>
#include <sensor_msgs/image_encodings.h>

#include "letbe/runtime_config.h"
#include "letbe/vision_pipeline.h"
#include "letbe/vision_report_io.h"

namespace letbe {
namespace {

struct IndexedTarget {
  int index = 0;
  PieceColor color = PieceColor::UNKNOWN;
  Target target;
};

std::string BoolText(bool value) {
  return value ? "true" : "false";
}

std::string CsvEscape(const std::string& value) {
  if (value.find_first_of(",\"\n\r") == std::string::npos) {
    return value;
  }
  std::string escaped = "\"";
  for (char ch : value) {
    if (ch == '"') {
      escaped += "\"\"";
    } else {
      escaped += ch;
    }
  }
  escaped += '"';
  return escaped;
}

std::string NowForPath() {
  const std::time_t raw_time = std::time(nullptr);
  std::tm tm_value;
  localtime_r(&raw_time, &tm_value);
  std::ostringstream oss;
  oss << std::put_time(&tm_value, "%Y%m%d_%H%M%S");
  return oss.str();
}

std::string Pad3(int value) {
  std::ostringstream oss;
  oss << std::setw(3) << std::setfill('0') << value;
  return oss.str();
}

double RectRatio(const cv::RotatedRect& rect) {
  const double width = rect.size.width;
  const double height = rect.size.height;
  if (width <= 1e-9 || height <= 1e-9) {
    return 0.0;
  }
  return std::max(width, height) / std::min(width, height);
}

double RadToDeg(double rad) {
  return rad * 180.0 / CV_PI;
}

cv::Mat ToBgrForReport(const cv::Mat& image) {
  if (image.empty()) {
    return cv::Mat();
  }
  cv::Mat bgr;
  if (image.channels() == 1) {
    cv::cvtColor(image, bgr, cv::COLOR_GRAY2BGR);
  } else if (image.channels() == 3) {
    bgr = image.clone();
  } else if (image.channels() == 4) {
    cv::cvtColor(image, bgr, cv::COLOR_BGRA2BGR);
  } else {
    image.convertTo(bgr, CV_8UC3);
  }
  return bgr;
}

cv::Mat MakeTile(const cv::Mat& image,
                 const std::string& label,
                 int tile_width,
                 int tile_height) {
  cv::Mat tile(tile_height, tile_width, CV_8UC3, cv::Scalar(245, 245, 245));
  cv::rectangle(tile, cv::Rect(0, 0, tile_width, tile_height),
                cv::Scalar(180, 180, 180), 1);
  cv::putText(tile, label, cv::Point(12, 24), cv::FONT_HERSHEY_SIMPLEX, 0.62,
              cv::Scalar(20, 20, 20), 2, cv::LINE_AA);

  cv::Mat bgr = ToBgrForReport(image);
  if (bgr.empty()) {
    cv::putText(tile, "empty", cv::Point(12, tile_height / 2),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 220), 2,
                cv::LINE_AA);
    return tile;
  }

  const int content_x = 10;
  const int content_y = 36;
  const int content_w = tile_width - 20;
  const int content_h = tile_height - 46;
  const double scale = std::min(static_cast<double>(content_w) / bgr.cols,
                                static_cast<double>(content_h) / bgr.rows);
  const int resized_w = std::max(1, static_cast<int>(std::round(bgr.cols * scale)));
  const int resized_h = std::max(1, static_cast<int>(std::round(bgr.rows * scale)));
  cv::Mat resized;
  cv::resize(bgr, resized, cv::Size(resized_w, resized_h));

  const int x = content_x + (content_w - resized_w) / 2;
  const int y = content_y + (content_h - resized_h) / 2;
  resized.copyTo(tile(cv::Rect(x, y, resized_w, resized_h)));
  return tile;
}

cv::Mat MakeGrid(const std::vector<std::pair<std::string, cv::Mat>>& items,
                 int cols,
                 int tile_width,
                 int tile_height) {
  if (items.empty()) {
    return cv::Mat();
  }
  const int rows = static_cast<int>((items.size() + cols - 1) / cols);
  cv::Mat grid(rows * tile_height, cols * tile_width, CV_8UC3,
               cv::Scalar(235, 235, 235));
  for (std::size_t i = 0; i < items.size(); ++i) {
    const int row = static_cast<int>(i) / cols;
    const int col = static_cast<int>(i) % cols;
    cv::Mat tile =
        MakeTile(items[i].second, items[i].first, tile_width, tile_height);
    tile.copyTo(grid(cv::Rect(col * tile_width, row * tile_height,
                              tile_width, tile_height)));
  }
  return grid;
}

std::vector<IndexedTarget> FlattenTargets(const VisionResult& result) {
  std::vector<IndexedTarget> targets;
  int index = 1;
  for (PieceColor color : ManagedPieceColors()) {
    const auto it = result.targets_by_color.find(color);
    if (it == result.targets_by_color.end()) {
      continue;
    }
    for (const Target& target : it->second) {
      targets.push_back(IndexedTarget{index, color, target});
      ++index;
    }
  }
  return targets;
}

cv::Scalar ColorForPiece(PieceColor color) {
  switch (color) {
    case PieceColor::YELLOW:
      return cv::Scalar(0, 230, 255);
    case PieceColor::PURPLE:
      return cv::Scalar(220, 80, 220);
    case PieceColor::GREEN:
      return cv::Scalar(40, 220, 40);
    case PieceColor::BLUE:
      return cv::Scalar(255, 120, 20);
    case PieceColor::ORANGE:
      return cv::Scalar(0, 150, 255);
    case PieceColor::BROWN:
      return cv::Scalar(40, 120, 180);
    case PieceColor::RED:
      return cv::Scalar(40, 40, 255);
    default:
      return cv::Scalar(255, 255, 255);
  }
}

bool IsCodedTarget(const Target& target) {
  const bool coded_color =
      target.color == PieceColor::YELLOW || target.color == PieceColor::PURPLE ||
      target.color == PieceColor::GREEN || target.color == PieceColor::BLUE ||
      target.color == PieceColor::BROWN;
  return coded_color && target.status_code != 0 && !target.code_mat.empty() &&
         target.code_mat.cols == 300 && target.code_mat.rows == 200;
}

bool HasUsefulMask(const cv::Mat& mask) {
  return !mask.empty() && cv::countNonZero(mask) > 0;
}

void DrawRotatedRect(cv::Mat* image,
                     const cv::RotatedRect& rect,
                     const cv::Scalar& color,
                     int thickness) {
  if (image == nullptr || image->empty()) {
    return;
  }
  cv::Point2f points[4];
  rect.points(points);
  for (int i = 0; i < 4; ++i) {
    cv::line(*image, points[i], points[(i + 1) % 4], color, thickness,
             cv::LINE_AA);
  }
}

void DrawYawArrow(cv::Mat* image,
                  const cv::Point2d& center,
                  double yaw_rad,
                  double length,
                  const cv::Scalar& color,
                  int thickness) {
  if (image == nullptr || image->empty()) {
    return;
  }
  const cv::Point2d end(center.x + std::cos(yaw_rad) * length,
                        center.y + std::sin(yaw_rad) * length);
  cv::arrowedLine(*image, center, end, color, thickness, cv::LINE_AA, 0, 0.22);
}

cv::Rect ExpandedRectFromRotated(const cv::RotatedRect& rect,
                                 int expand_px,
                                 const cv::Size& image_size) {
  cv::Point2f points[4];
  rect.points(points);
  std::vector<cv::Point2f> corners(points, points + 4);
  cv::Rect roi = cv::boundingRect(corners);
  roi.x -= expand_px;
  roi.y -= expand_px;
  roi.width += 2 * expand_px;
  roi.height += 2 * expand_px;
  roi &= cv::Rect(0, 0, image_size.width, image_size.height);
  return roi;
}

cv::RotatedRect ShiftRect(const cv::RotatedRect& rect, const cv::Point& delta) {
  cv::RotatedRect shifted = rect;
  shifted.center.x += static_cast<float>(delta.x);
  shifted.center.y += static_cast<float>(delta.y);
  return shifted;
}

cv::Mat AnnotateCodeMat(const IndexedTarget& item) {
  const Target& target = item.target;
  cv::Mat bgr = ToBgrForReport(target.code_mat);
  if (bgr.empty()) {
    return cv::Mat();
  }
  cv::Mat canvas;
  cv::resize(bgr, canvas, cv::Size(bgr.cols * 2, bgr.rows * 2),
             0.0, 0.0, cv::INTER_NEAREST);

  if (IsCodedTarget(target)) {
    const int cell_w = canvas.cols / 3;
    const int cell_h = canvas.rows / 2;
    for (int col = 1; col < 3; ++col) {
      cv::line(canvas, cv::Point(col * cell_w, 0),
               cv::Point(col * cell_w, canvas.rows), cv::Scalar(0, 255, 255), 2);
    }
    cv::line(canvas, cv::Point(0, cell_h), cv::Point(canvas.cols, cell_h),
             cv::Scalar(0, 255, 255), 2);
    int bit_index = 0;
    for (int row = 0; row < 2; ++row) {
      for (int col = 0; col < 3; ++col) {
        const bool on = (target.status_code & (1 << bit_index)) != 0;
        std::ostringstream label;
        label << "b" << bit_index << "=" << (on ? "1" : "0");
        cv::putText(canvas, label.str(),
                    cv::Point(col * cell_w + 8, row * cell_h + 28),
                    cv::FONT_HERSHEY_SIMPLEX, 0.55,
                    on ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 2,
                    cv::LINE_AA);
        ++bit_index;
      }
    }
  }

  const int footer_h = 64;
  cv::Mat output(canvas.rows + footer_h, canvas.cols, CV_8UC3,
                 cv::Scalar(250, 250, 250));
  canvas.copyTo(output(cv::Rect(0, 0, canvas.cols, canvas.rows)));
  std::ostringstream title;
  title << "#" << item.index << " " << PieceColorToString(item.color)
        << " code=" << target.status_code
        << " raw=" << target.raw_status_code
        << " updown=" << (target.updown ? "T" : "F");
  cv::putText(output, title.str(), cv::Point(8, canvas.rows + 24),
              cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(20, 20, 20), 2,
              cv::LINE_AA);
  cv::putText(output,
              target.status_code_repaired ? "hamming repaired" : "direct decode",
              cv::Point(8, canvas.rows + 50), cv::FONT_HERSHEY_SIMPLEX, 0.48,
              target.status_code_repaired ? cv::Scalar(0, 120, 255)
                                          : cv::Scalar(90, 90, 90),
              1, cv::LINE_AA);
  return output;
}

cv::Mat MakePipelineOverview(const VisionResult& result) {
  std::vector<std::pair<std::string, cv::Mat>> items = {
      {"01 raw rectified", result.raw_image},
      {"02 working image", result.working_image},
      {"03 kmeans/preprocessed", result.preprocessed_image},
      {"04 gray", result.gray_image},
      {"05 otsu binary", result.otsu_mask},
      {"06 inverted", result.inverted_mask},
      {"07 final mask", result.binary_mask},
  };
  if (HasUsefulMask(result.top_face_mask)) {
    items.push_back({"08 top-face mask", result.top_face_mask});
    items.push_back({"09 annotated result", result.annotated});
  } else {
    items.push_back({"08 annotated result", result.annotated});
  }
  return MakeGrid(items, 3, 420, 280);
}

cv::Mat MakeCodeOverview(const std::vector<IndexedTarget>& targets) {
  std::vector<std::pair<std::string, cv::Mat>> items;
  int coded_index = 1;
  for (const IndexedTarget& item : targets) {
    if (!IsCodedTarget(item.target)) {
      continue;
    }
    std::ostringstream label;
    label << "coded " << Pad3(coded_index) << " / target #" << item.index
          << " " << PieceColorToString(item.color)
          << " code " << item.target.status_code;
    items.push_back({label.str(), AnnotateCodeMat(item)});
    ++coded_index;
  }
  if (items.empty()) {
    return cv::Mat();
  }
  return MakeGrid(items, 4, 280, 260);
}

cv::Mat MakeAngleOverview(const VisionResult& result,
                          const std::vector<IndexedTarget>& targets) {
  cv::Mat canvas = result.working_image.empty() ? result.raw_image.clone()
                                                : result.working_image.clone();
  if (canvas.empty()) {
    canvas = cv::Mat(720, 1280, CV_8UC3, cv::Scalar(30, 30, 30));
  }
  if (canvas.channels() == 1) {
    cv::cvtColor(canvas, canvas, cv::COLOR_GRAY2BGR);
  }

  for (const IndexedTarget& item : targets) {
    const Target& target = item.target;

    const cv::Point2d center(target.rect.center.x, target.rect.center.y);
    const double length =
        std::max(45.0, 0.55 * std::max(target.rect.size.width,
                                       target.rect.size.height));
    DrawYawArrow(&canvas, center, target.yaw, length, cv::Scalar(0, 0, 255), 3);
    cv::circle(canvas, center, 3, cv::Scalar(0, 0, 255), -1, cv::LINE_AA);

    std::ostringstream label;
    label << std::fixed << std::setprecision(1) << RadToDeg(target.yaw)
          << "deg";
    cv::putText(canvas, label.str(),
                cv::Point(static_cast<int>(center.x) + 8,
                          static_cast<int>(center.y) - 8),
                cv::FONT_HERSHEY_SIMPLEX, 0.46, cv::Scalar(255, 255, 255), 2,
                cv::LINE_AA);
  }
  return canvas;
}

cv::Mat AnnotateNormalizedAngle(const IndexedTarget& item) {
  cv::Mat normalized = ToBgrForReport(item.target.code_mat);
  if (normalized.empty()) {
    return cv::Mat();
  }
  cv::resize(normalized, normalized,
             cv::Size(normalized.cols * 2, normalized.rows * 2), 0.0, 0.0,
             cv::INTER_NEAREST);
  const cv::Point2d center(normalized.cols / 2.0, normalized.rows / 2.0);
  DrawYawArrow(&normalized, center, 0.0, normalized.cols * 0.35,
               cv::Scalar(0, 0, 255), 3);
  cv::putText(normalized, "normalized +x axis",
              cv::Point(10, normalized.rows - 14), cv::FONT_HERSHEY_SIMPLEX,
              0.5, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
  if (IsCodedTarget(item.target)) {
    const int cell_w = normalized.cols / 3;
    const int cell_h = normalized.rows / 2;
    for (int col = 1; col < 3; ++col) {
      cv::line(normalized, cv::Point(col * cell_w, 0),
               cv::Point(col * cell_w, normalized.rows),
               cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
    }
    cv::line(normalized, cv::Point(0, cell_h),
             cv::Point(normalized.cols, cell_h), cv::Scalar(0, 255, 255), 2,
             cv::LINE_AA);
  }
  return normalized;
}

cv::Mat MakeAngleCard(const VisionResult& result, const IndexedTarget& item) {
  const Target& target = item.target;
  const cv::Mat source = result.working_image.empty() ? result.raw_image
                                                      : result.working_image;
  cv::Mat crop;
  if (!source.empty()) {
    const cv::Rect roi = ExpandedRectFromRotated(target.rect, 45, source.size());
    crop = source(roi).clone();
    const cv::Point delta(-roi.x, -roi.y);
    DrawRotatedRect(&crop, ShiftRect(target.rect, delta),
                    ColorForPiece(item.color), 2);
    const cv::Point2d local_center(target.rect.center.x - roi.x,
                                   target.rect.center.y - roi.y);
    const cv::Point2d local_pick(target.pick_point.x - roi.x,
                                 target.pick_point.y - roi.y);
    const cv::Point2d local_legacy(target.legacy_pick_point.x - roi.x,
                                   target.legacy_pick_point.y - roi.y);
    const cv::Point2d local_stable(target.stable_pick_point.x - roi.x,
                                   target.stable_pick_point.y - roi.y);
    const double length =
        std::max(40.0, 0.55 * std::max(target.rect.size.width,
                                       target.rect.size.height));
    DrawYawArrow(&crop, local_center, target.yaw, length,
                 cv::Scalar(0, 0, 255), 3);
    cv::circle(crop, local_center, 4, cv::Scalar(255, 255, 255), -1,
               cv::LINE_AA);
    if (target.stable_pick_point_available) {
      if (target.stable_pick_point_selected) {
        cv::circle(crop, local_legacy, 4, cv::Scalar(255, 0, 0), 2,
                   cv::LINE_AA);
      } else {
        cv::circle(crop, local_stable, 4, cv::Scalar(0, 0, 255), 2,
                   cv::LINE_AA);
      }
    }
    cv::circle(crop, local_pick, 5, cv::Scalar(0, 255, 255), -1, cv::LINE_AA);
  }

  const cv::Mat normalized = AnnotateNormalizedAngle(item);
  std::vector<std::pair<std::string, cv::Mat>> items = {
      {"source crop: rect + yaw + pick", crop},
      {"normalized target: canonical +x", normalized},
  };
  cv::Mat grid = MakeGrid(items, 2, 380, 285);
  if (grid.empty()) {
    grid = cv::Mat(285, 760, CV_8UC3, cv::Scalar(245, 245, 245));
  }

  const int footer_h = 96;
  cv::Mat output(grid.rows + footer_h, grid.cols, CV_8UC3,
                 cv::Scalar(250, 250, 250));
  grid.copyTo(output(cv::Rect(0, 0, grid.cols, grid.rows)));

  std::ostringstream title;
  title << "#" << item.index << " " << PieceColorToString(item.color)
        << " yaw=" << std::fixed << std::setprecision(2)
        << RadToDeg(target.yaw) << "deg"
        << " rect_angle=" << target.rect.angle << "deg"
        << " ratio=" << RectRatio(target.rect);
  cv::putText(output, title.str(), cv::Point(12, grid.rows + 28),
              cv::FONT_HERSHEY_SIMPLEX, 0.62, cv::Scalar(20, 20, 20), 2,
              cv::LINE_AA);

  std::ostringstream detail;
  detail << "center=(" << std::setprecision(1) << target.rect.center.x << ","
         << target.rect.center.y << ") pick=(" << target.pick_point.x << ","
         << target.pick_point.y << ") legacy=(" << target.legacy_pick_point.x
         << "," << target.legacy_pick_point.y << ") stable=("
         << target.stable_pick_point.x << "," << target.stable_pick_point.y
         << ") updown=" << (target.updown ? "true" : "false")
         << " code=" << target.status_code;
  cv::putText(output, detail.str(), cv::Point(12, grid.rows + 58),
              cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(60, 60, 60), 1,
              cv::LINE_AA);
  cv::putText(output,
              "image coordinate convention: +u right, +v down; positive yaw appears clockwise",
              cv::Point(12, grid.rows + 84), cv::FONT_HERSHEY_SIMPLEX, 0.5,
              cv::Scalar(90, 90, 90), 1, cv::LINE_AA);
  return output;
}

cv::Mat MakeAngleCardsOverview(const VisionResult& result,
                               const std::vector<IndexedTarget>& targets) {
  std::vector<std::pair<std::string, cv::Mat>> items;
  for (const IndexedTarget& item : targets) {
    std::ostringstream label;
    label << "#" << item.index << " " << PieceColorToString(item.color)
          << " yaw " << std::fixed << std::setprecision(1)
          << RadToDeg(item.target.yaw) << "deg";
    items.push_back({label.str(), MakeAngleCard(result, item)});
  }
  if (items.empty()) {
    return cv::Mat();
  }
  return MakeGrid(items, 2, 520, 360);
}

std::string CountSummary(const VisionResult& result) {
  std::ostringstream oss;
  oss << "total=" << result.total_targets;
  for (PieceColor color : ManagedPieceColors()) {
    const auto it = result.targets_by_color.find(color);
    const int count =
        it == result.targets_by_color.end() ? 0 : static_cast<int>(it->second.size());
    oss << " " << PieceColorToString(color) << "=" << count;
  }
  return oss.str();
}

void WriteRelevantConfigSnapshot(const AppConfig& config,
                                 const std::filesystem::path& path,
                                 const std::string& image_topic) {
  std::ofstream out(path);
  out << "camera:\n";
  out << "  color_image_topic: \"" << image_topic << "\"\n";
  out << "  color_width: " << config.camera.color_width << "\n";
  out << "  color_height: " << config.camera.color_height << "\n";
  out << "  color_fps: " << config.camera.color_fps << "\n";
  out << "  color_exposure: " << config.camera.color_exposure << "\n";
  out << "  color_gain: " << config.camera.color_gain << "\n";
  out << "vision:\n";
  out << "  mirror_image: " << BoolText(config.vision.mirror_image) << "\n";
  out << "  use_kmeans: " << BoolText(config.vision.use_kmeans) << "\n";
  out << "  kmeans_clusters: " << config.vision.kmeans_clusters << "\n";
  out << "  kmeans_attempts: " << config.vision.kmeans_attempts << "\n";
  out << "  erode_kernel_size: " << config.vision.erode_kernel_size << "\n";
  out << "  contour_min_area: " << config.vision.contour_min_area << "\n";
  out << "  contour_max_area: " << config.vision.contour_max_area << "\n";
  out << "  square_ratio_min: " << config.vision.square_ratio_min << "\n";
  out << "  square_ratio_max: " << config.vision.square_ratio_max << "\n";
  out << "  coded_ratio_min: " << config.vision.coded_ratio_min << "\n";
  out << "  coded_ratio_max: " << config.vision.coded_ratio_max << "\n";
  out << "  line_ratio_min: " << config.vision.line_ratio_min << "\n";
  out << "  line_ratio_max: " << config.vision.line_ratio_max << "\n";
  out << "  code_sample_margin_px: " << config.vision.code_sample_margin_px << "\n";
  out << "  code_sample_min_on_ratio: "
      << config.vision.code_sample_min_on_ratio << "\n";
  out << "  code_decode_repair_enabled: "
      << BoolText(config.vision.code_decode_repair_enabled) << "\n";
  out << "  code_decode_max_hamming_distance: "
      << config.vision.code_decode_max_hamming_distance << "\n";
  const TopFaceRefineConfig& top_face = config.vision.top_face_refine;
  out << "  top_face_refine:\n";
  out << "    enabled: " << BoolText(top_face.enabled) << "\n";
  out << "    required: " << BoolText(top_face.required) << "\n";
  out << "    roi_expand_px: " << top_face.roi_expand_px << "\n";
  out << "    highlight_v_max: " << top_face.highlight_v_max << "\n";
  out << "    hist_h_bins: " << top_face.hist_h_bins << "\n";
  out << "    hist_s_bins: " << top_face.hist_s_bins << "\n";
  out << "    default_h_radius: " << top_face.default_h_radius << "\n";
  out << "    default_s_radius: " << top_face.default_s_radius << "\n";
  out << "    v_lower_radius: " << top_face.v_lower_radius << "\n";
  out << "    v_upper_radius: " << top_face.v_upper_radius << "\n";
  out << "    red_h_radius: " << top_face.red_h_radius << "\n";
  out << "    red_s_radius: " << top_face.red_s_radius << "\n";
  out << "    close_kernel: " << top_face.close_kernel << "\n";
  out << "    open_kernel: " << top_face.open_kernel << "\n";
  out << "    min_candidate_pixels: " << top_face.min_candidate_pixels << "\n";
  out << "    min_peak_pixels: " << top_face.min_peak_pixels << "\n";
  out << "    min_peak_ratio: " << top_face.min_peak_ratio << "\n";
  out << "    min_largest_component_ratio: "
      << top_face.min_largest_component_ratio << "\n";
  out << "    max_second_component_ratio: "
      << top_face.max_second_component_ratio << "\n";
  out << "    max_center_shift_short_side_ratio: "
      << top_face.max_center_shift_short_side_ratio << "\n";
  out << "    square_area_ratio_min: " << top_face.square_area_ratio_min
      << "\n";
  out << "    square_area_ratio_max: " << top_face.square_area_ratio_max
      << "\n";
  out << "    coded_area_ratio_min: " << top_face.coded_area_ratio_min << "\n";
  out << "    coded_area_ratio_max: " << top_face.coded_area_ratio_max << "\n";
  out << "    coded_shape_ratio_min: " << top_face.coded_shape_ratio_min
      << "\n";
  out << "    coded_shape_ratio_max: " << top_face.coded_shape_ratio_max
      << "\n";
  out << "    line_area_ratio_min: " << top_face.line_area_ratio_min << "\n";
  out << "    line_area_ratio_max: " << top_face.line_area_ratio_max << "\n";
  out << "strategy:\n";
  out << "  reference_point_mode: "
      << (config.strategy.reference_point_mode == ReferencePointMode::kStable
              ? "stable"
              : "legacy")
      << "\n";
  out << "  stable_orange_enabled: "
      << BoolText(config.strategy.stable_orange_enabled) << "\n";
  out << "  stable_red_enabled: "
      << BoolText(config.strategy.stable_red_enabled) << "\n";
  out << "  stable_yellow_enabled: "
      << BoolText(config.strategy.stable_yellow_enabled) << "\n";
  out << "  stable_purple_enabled: "
      << BoolText(config.strategy.stable_purple_enabled) << "\n";
  out << "  stable_green_enabled: "
      << BoolText(config.strategy.stable_green_enabled) << "\n";
  out << "  stable_blue_enabled: "
      << BoolText(config.strategy.stable_blue_enabled) << "\n";
  out << "  stable_brown_enabled: "
      << BoolText(config.strategy.stable_brown_enabled) << "\n";
  out << "required_strategy:\n";
  out << "  mode: " << config.strategy.required_mode << "\n";
  out << "  precomputed_plan_path: "
      << config.strategy.required_precomputed_plan_path << "\n";
  out << "  min_colors_per_row: "
      << config.strategy.required_min_colors_per_row << "\n";
  out << "  verify_precomputed_plan: "
      << BoolText(config.strategy.required_verify_precomputed_plan) << "\n";
  out << "  fallback_to_support_first: "
      << BoolText(config.strategy.required_fallback_to_support_first) << "\n";
}

}  // namespace

class VisionReportCaptureNode {
 public:
  VisionReportCaptureNode() : nh_(), pnh_("~"), image_transport_(nh_) {}

  bool Init() {
    std::string error;
    if (!LoadConfig(pnh_, &config_, &error)) {
      ROS_ERROR_STREAM("failed to load config: " << error);
      return false;
    }

    output_root_ = config_.vision.debug_output_dir;
    pnh_.param("output_root", output_root_, output_root_);
    pnh_.param("show_window", show_window_, show_window_);
    pnh_.param("manual_save_on_enter", manual_save_on_enter_,
               manual_save_on_enter_);
    pnh_.param("save_on_first_frame", save_on_first_frame_,
               save_on_first_frame_);
    pnh_.param("window_name", window_name_, window_name_);
    pnh_.param("preview_width", preview_width_, preview_width_);
    pnh_.param("preview_height", preview_height_, preview_height_);

    pipeline_ = std::make_unique<VisionPipeline>(config_);
    if (!pipeline_->Initialize(&error)) {
      ROS_ERROR_STREAM("failed to initialize vision pipeline: " << error);
      return false;
    }

    session_dir_ = std::filesystem::path(output_root_) /
                   ("session_" + NowForPath());
    std::filesystem::create_directories(session_dir_);

    image_sub_ = image_transport_.subscribe(
        config_.camera.color_image_topic, 1,
        &VisionReportCaptureNode::ImageCallback, this);

    ROS_INFO_STREAM("vision report capture subscribed to "
                    << config_.camera.color_image_topic
                    << ", session_dir=" << session_dir_.string()
                    << ", ENTER saves one complete shot, q exits");
    return true;
  }

 private:
  void ImageCallback(const sensor_msgs::ImageConstPtr& msg) {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception& e) {
      ROS_ERROR_STREAM("cv_bridge conversion failed: " << e.what());
      return;
    }

    VisionResult result;
    std::string error;
    const bool ok = pipeline_->Process(cv_ptr->image, &result, &error);
    if (!ok) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "vision pipeline reported error, but report artifacts will still "
               "be available if detection images were produced: "
                   << error);
    }
    if (result.annotated.empty()) {
      return;
    }

    ++frame_index_;
    ROS_INFO_STREAM_THROTTLE(1.0, CountSummary(result));
    latest_result_ = result;
    have_latest_result_ = true;

    if (save_on_first_frame_ && !saved_first_frame_) {
      SaveShot(latest_result_);
      saved_first_frame_ = true;
    }

    if (!show_window_) {
      return;
    }
    cv::Mat display = MakePreview(result);
    cv::imshow(window_name_, display);
    const int key = cv::waitKey(30);
    if (manual_save_on_enter_ && (key == 10 || key == 13)) {
      SaveShot(latest_result_);
    } else if (key == 'q' || key == 'Q' || key == 27) {
      ROS_WARN("vision report capture exit requested");
      ros::shutdown();
    }
  }

  cv::Mat MakePreview(const VisionResult& result) const {
    cv::Mat display = result.annotated.clone();
    if (display.empty()) {
      display = cv::Mat(720, 1280, CV_8UC3, cv::Scalar(30, 30, 30));
    }
    std::ostringstream line;
    line << "ENTER: save report shot | q: quit | " << CountSummary(result);
    cv::putText(display, line.str(), cv::Point(20, display.rows - 24),
                cv::FONT_HERSHEY_SIMPLEX, 0.65, cv::Scalar(0, 255, 255), 2,
                cv::LINE_AA);
    if (preview_width_ > 0 && preview_height_ > 0 &&
        (display.cols > preview_width_ || display.rows > preview_height_)) {
      const double scale = std::min(static_cast<double>(preview_width_) / display.cols,
                                    static_cast<double>(preview_height_) / display.rows);
      cv::resize(display, display,
                 cv::Size(std::max(1, static_cast<int>(display.cols * scale)),
                          std::max(1, static_cast<int>(display.rows * scale))));
    }
    return display;
  }

  void SaveShot(const VisionResult& result) {
    try {
      ++shot_index_;
      const std::filesystem::path shot_dir =
          session_dir_ / ("shot_" + Pad3(shot_index_));
      const std::filesystem::path code_dir = shot_dir / "code_mats";
      const std::filesystem::path normalized_dir = shot_dir / "normalized_targets";
      const std::filesystem::path angle_dir = shot_dir / "angle_targets";
      std::filesystem::create_directories(code_dir);
      std::filesystem::create_directories(normalized_dir);
      std::filesystem::create_directories(angle_dir);

      const auto write_image = [&](const std::string& name,
                                   const cv::Mat& image) {
        if (!image.empty()) {
          cv::imwrite((shot_dir / name).string(), image);
        }
      };

      write_image("01_raw_rectified.png", result.raw_image);
      write_image("02_working_image.png", result.working_image);
      write_image("03_kmeans_preprocessed.png", result.preprocessed_image);
      write_image("04_gray.png", result.gray_image);
      write_image("05_otsu_binary.png", result.otsu_mask);
      write_image("06_inverted_mask.png", result.inverted_mask);
      write_image("07_final_mask.png", result.binary_mask);
      if (HasUsefulMask(result.top_face_mask)) {
        write_image("08_topface_mask.png", result.top_face_mask);
        write_image("09_annotated_final.png", result.annotated);
      } else {
        write_image("08_annotated_final.png", result.annotated);
      }

      const cv::Mat pipeline_overview = MakePipelineOverview(result);
      write_image("10_pipeline_overview.png", pipeline_overview);

      const std::vector<IndexedTarget> targets = FlattenTargets(result);
      SaveTargets(result, targets, shot_dir, code_dir, normalized_dir);

      vision_report_io::SaveResult top_face_save_result;
      std::string top_face_error;
      if (!vision_report_io::SaveTopFaceDiagnostics(
              shot_dir, result, &top_face_save_result, &top_face_error)) {
        throw std::runtime_error(top_face_error);
      }

      const cv::Mat code_overview = MakeCodeOverview(targets);
      write_image("11_code_decode_overview.png", code_overview);
      write_image("12_angle_overview.png", MakeAngleOverview(result, targets));
      write_image("13_angle_targets_overview.png",
                  MakeAngleCardsOverview(result, targets));
      SaveAngleCards(result, targets, angle_dir);

      WriteSummary(result, targets, shot_dir);
      WriteAngleExplanation(targets, shot_dir);
      WriteRelevantConfigSnapshot(config_, shot_dir / "config_snapshot.yaml",
                                  config_.camera.color_image_topic);
      ROS_WARN_STREAM("saved complete vision report shot: "
                      << shot_dir.string());
    } catch (const std::exception& e) {
      ROS_ERROR_STREAM("failed to save vision report shot: " << e.what());
    }
  }

  void SaveTargets(const VisionResult& result,
                   const std::vector<IndexedTarget>& targets,
                   const std::filesystem::path& shot_dir,
                   const std::filesystem::path& code_dir,
                   const std::filesystem::path& normalized_dir) const {
    std::ofstream csv(shot_dir / "targets.csv");
    std::ofstream code_csv(shot_dir / "code_decode_summary.csv");
    csv << "execution_ready,gate_block_reason,gate_refinement_succeeded,"
           "gate_total_targets,index,color,raw_status_code,status_code,"
           "status_code_repaired,updown,"
           "yaw_deg,pick_u,pick_v,legacy_pick_u,legacy_pick_v,stable_pick_u,"
           "stable_pick_v,stable_available,stable_selected,top_face_refined,"
           "top_face_success,top_face_failure_code,"
           "coarse_rect_cx,coarse_rect_cy,coarse_rect_w,coarse_rect_h,"
           "refined_rect_cx,refined_rect_cy,refined_rect_w,refined_rect_h,"
           "rect_cx,rect_cy,rect_w,rect_h,rect_angle_deg,rect_ratio,"
           "normalized_image,code_mat_annotated\n";
    code_csv << "coded_index,target_index,color,raw_status_code,status_code,"
                "status_code_repaired,updown,code_mat_annotated\n";

    int coded_index = 1;
    for (const IndexedTarget& item : targets) {
      const Target& target = item.target;
      const std::string prefix =
          "target_" + Pad3(item.index) + "_" + PieceColorToString(item.color);
      const std::filesystem::path normalized_path =
          normalized_dir / (prefix + "_normalized.png");
      if (!target.code_mat.empty()) {
        cv::imwrite(normalized_path.string(), target.code_mat);
      }

      std::filesystem::path annotated_code_path;
      if (IsCodedTarget(target)) {
        const std::string coded_prefix =
            "coded_" + Pad3(coded_index) + "_" + prefix + "_code_" +
            std::to_string(target.status_code);
        annotated_code_path = code_dir / (coded_prefix + ".png");
        const cv::Mat annotated_code = AnnotateCodeMat(item);
        if (!annotated_code.empty()) {
          cv::imwrite(annotated_code_path.string(), annotated_code);
        }
        code_csv << coded_index << "," << item.index << ","
                 << PieceColorToString(item.color) << ","
                 << target.raw_status_code << "," << target.status_code << ","
                 << BoolText(target.status_code_repaired) << ","
                 << BoolText(target.updown) << ","
                 << CsvEscape(annotated_code_path.string()) << "\n";
        ++coded_index;
      }

      csv << BoolText(result.execution_ready) << ","
          << CsvEscape(result.gate.block_reason) << ","
          << result.gate.refinement_succeeded << ","
          << result.gate.total_targets << "," << item.index << ","
          << PieceColorToString(item.color) << ","
          << target.raw_status_code << "," << target.status_code << ","
          << BoolText(target.status_code_repaired) << ","
          << BoolText(target.updown) << "," << RadToDeg(target.yaw) << ","
          << target.pick_point.x << "," << target.pick_point.y << ","
          << target.legacy_pick_point.x << "," << target.legacy_pick_point.y
          << "," << target.stable_pick_point.x << ","
          << target.stable_pick_point.y << ","
          << BoolText(target.stable_pick_point_available) << ","
          << BoolText(target.stable_pick_point_selected) << ","
          << BoolText(target.top_face_refined) << ","
          << BoolText(target.top_face.success) << ","
          << CsvEscape(ToCString(target.top_face.failure_code)) << ","
          << target.coarse_rect.center.x << ","
          << target.coarse_rect.center.y << ","
          << target.coarse_rect.size.width << ","
          << target.coarse_rect.size.height << ","
          << target.top_face.refined_rect.center.x << ","
          << target.top_face.refined_rect.center.y << ","
          << target.top_face.refined_rect.size.width << ","
          << target.top_face.refined_rect.size.height << ","
          << target.rect.center.x << "," << target.rect.center.y << ","
          << target.rect.size.width << "," << target.rect.size.height << ","
          << target.rect.angle << "," << RectRatio(target.rect) << ","
          << CsvEscape(normalized_path.string()) << ","
          << CsvEscape(annotated_code_path.string()) << "\n";
    }
  }

  void SaveAngleCards(const VisionResult& result,
                      const std::vector<IndexedTarget>& targets,
                      const std::filesystem::path& angle_dir) const {
    for (const IndexedTarget& item : targets) {
      const std::string prefix =
          "target_" + Pad3(item.index) + "_" + PieceColorToString(item.color);
      const cv::Mat card = MakeAngleCard(result, item);
      if (!card.empty()) {
        cv::imwrite((angle_dir / (prefix + "_angle.png")).string(), card);
      }
    }
  }

  void WriteAngleExplanation(const std::vector<IndexedTarget>& targets,
                             const std::filesystem::path& shot_dir) const {
    std::ofstream out(shot_dir / "angle_explanation.md");
    out << "# Vision Yaw Explanation\n\n";
    out << "This file explains the angle materials saved in this shot.\n\n";
    out << "## Coordinate Convention\n\n";
    out << "The visual yaw is defined in image coordinates, not robot coordinates.\n\n";
    out << "```text\n";
    out << "+u: image x direction, right\n";
    out << "+v: image y direction, down\n";
    out << "yaw arrow on report images = (cos(yaw), sin(yaw))\n";
    out << "```\n\n";
    out << "Because image +v points downward, positive yaw appears clockwise in the "
           "saved images.\n\n";

    out << "## How yaw is computed\n\n";
    out << "For every contour, the detector first computes `cv::minAreaRect`. "
           "The four rectangle corners are then used to build an affine transform "
           "from the source image to the normalized target image. The saved yaw "
           "is the direction of the normalized target +x axis after mapping it "
           "back to the source image.\n\n";
    out << "The implementation uses the same branch as `SetCodeMat`:\n\n";
    out << "```text\n";
    out << "if rect.height < rect.width:\n";
    out << "    yaw = -abs(rect.angle)\n";
    out << "else:\n";
    out << "    yaw = 90 - abs(rect.angle)\n";
    out << "if coded_piece.updown:\n";
    out << "    yaw = yaw + 180 deg\n";
    out << "```\n\n";
    out << "The `updown` correction is only used by coded pieces whose 2x3 code "
           "has a 180-degree equivalent direction. This keeps the decoded piece "
           "orientation consistent with its canonical 2x3 template.\n\n";

    out << "## Files\n\n";
    out << "- `12_angle_overview.png`: full image with one yaw arrow per detected target.\n";
    out << "- `13_angle_targets_overview.png`: overview of per-target angle cards.\n";
    out << "- `angle_targets/`: one angle card for each detected target.\n";
    out << "- `targets.csv`: numerical yaw in `yaw_deg`, plus `rect_angle_deg` and "
           "`updown`.\n\n";

    out << "## Target yaw table\n\n";
    out << "| # | color | yaw_deg | rect_angle_deg | updown | code |\n";
    out << "|---:|---|---:|---:|---|---:|\n";
    for (const IndexedTarget& item : targets) {
      const Target& target = item.target;
      out << "| " << item.index << " | " << PieceColorToString(item.color)
          << " | " << std::fixed << std::setprecision(2)
          << RadToDeg(target.yaw) << " | " << target.rect.angle << " | "
          << BoolText(target.updown) << " | " << target.status_code
          << " |\n";
    }
  }

  void WriteSummary(const VisionResult& result,
                    const std::vector<IndexedTarget>& targets,
                    const std::filesystem::path& shot_dir) const {
    std::ofstream out(shot_dir / "summary.md");
    out << "# Vision Report Shot\n\n";
    out << "- image_topic: `" << config_.camera.color_image_topic << "`\n";
    out << "- execution_ready: `" << BoolText(result.execution_ready) << "`\n";
    out << "- gate.block_reason: `" << result.gate.block_reason << "`\n";
    out << "- gate.refinement_succeeded / gate.total_targets: `"
        << result.gate.refinement_succeeded << " / " << result.gate.total_targets
        << "`\n";
    out << "- total_targets: `" << result.total_targets << "`\n";
    out << "- expected_total_targets: `"
        << config_.vision.expected_total_targets << "`\n";
    out << "- reference_point_mode: `"
        << (config_.strategy.reference_point_mode == ReferencePointMode::kStable
                ? "stable"
                : "legacy")
        << "`\n";
    out << "- pipeline_error_tolerant_save: `true`\n\n";

    out << "## Counts\n\n";
    out << "| color | count |\n";
    out << "|---|---:|\n";
    for (PieceColor color : ManagedPieceColors()) {
      const auto it = result.targets_by_color.find(color);
      const int count =
          it == result.targets_by_color.end() ? 0 : static_cast<int>(it->second.size());
      out << "| " << PieceColorToString(color) << " | " << count << " |\n";
    }

    out << "\n## 2x3 Status Code Rule\n\n";
    out << "The coded pieces are normalized to a 300x200 image and sampled as a "
           "3-column by 2-row grid.\n\n";
    out << "```text\n";
    out << "bit0 bit1 bit2\n";
    out << "bit3 bit4 bit5\n";
    out << "status_code = sum(bit_i * 2^i)\n";
    out << "```\n\n";
    out << "Current mapping:\n\n";
    out << "| color | valid code |\n";
    out << "|---|---|\n";
    out << "| PURPLE | 39, 57 |\n";
    out << "| YELLOW | 60, 15 |\n";
    out << "| GREEN | 30 |\n";
    out << "| BLUE | 51 |\n";
    out << "| BROWN | 58, 23 |\n\n";

    out << "## Targets\n\n";
    out << "| # | color | code | raw | repaired | updown | yaw_deg | pick_u | pick_v | legacy_u | legacy_v | stable_u | stable_v | stable | top_face.success | failure_code | coarse center | coarse size | refined center | refined size |\n";
    out << "|---:|---|---:|---:|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|---|---|---|---|---|\n";
    for (const IndexedTarget& item : targets) {
      const Target& target = item.target;
      out << "| " << item.index << " | " << PieceColorToString(item.color)
          << " | " << target.status_code << " | " << target.raw_status_code
          << " | " << BoolText(target.status_code_repaired) << " | "
          << BoolText(target.updown) << " | " << std::fixed
          << std::setprecision(2) << RadToDeg(target.yaw) << " | "
          << target.pick_point.x << " | " << target.pick_point.y << " | "
          << target.legacy_pick_point.x << " | "
          << target.legacy_pick_point.y << " | "
          << target.stable_pick_point.x << " | "
          << target.stable_pick_point.y << " | "
          << BoolText(target.stable_pick_point_selected) << " | "
          << BoolText(target.top_face.success) << " | "
          << ToCString(target.top_face.failure_code) << " | ("
          << target.coarse_rect.center.x << ", "
          << target.coarse_rect.center.y << ") | ("
          << target.coarse_rect.size.width << " x "
          << target.coarse_rect.size.height << ") | ("
          << target.top_face.refined_rect.center.x << ", "
          << target.top_face.refined_rect.center.y << ") | ("
          << target.top_face.refined_rect.size.width << " x "
          << target.top_face.refined_rect.size.height << ") |\n";
    }

    out << "\n## Files\n\n";
    out << "- `10_pipeline_overview.png`: one-frame full visual pipeline.\n";
    out << "- `11_code_decode_overview.png`: 2x3 code decoding overview for coded pieces.\n";
    out << "- `12_angle_overview.png`: full-image yaw arrows and angle labels.\n";
    out << "- `13_angle_targets_overview.png`: per-target angle explanation cards.\n";
    out << "- `targets.csv`: machine-readable target details.\n";
    out << "- `top_face_diagnostics.csv`: stable per-target top-face refinement diagnostics.\n";
    out << "- `top_face_targets/`: non-empty candidate, HSV, and refined masks.\n";
    out << "- `code_decode_summary.csv`: only the 2x3 coded targets; `coded_index` is continuous, `target_index` is the global target id.\n";
    out << "- `code_mats/`: annotated 2x3 code images.\n";
    out << "- `normalized_targets/`: normalized target images before code decoding.\n";
    out << "- `angle_targets/`: per-target source crop, yaw arrow, and normalized-axis cards.\n";
    out << "- `angle_explanation.md`: report-ready explanation of visual yaw.\n";
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_sub_;
  AppConfig config_;
  std::unique_ptr<VisionPipeline> pipeline_;
  std::filesystem::path session_dir_;
  std::string output_root_;
  std::string window_name_ = "letbe_vision_report_capture";
  bool show_window_ = true;
  bool manual_save_on_enter_ = true;
  bool save_on_first_frame_ = false;
  bool saved_first_frame_ = false;
  bool have_latest_result_ = false;
  int preview_width_ = 1280;
  int preview_height_ = 720;
  int frame_index_ = 0;
  int shot_index_ = 0;
  VisionResult latest_result_;
};

}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "vision_report_capture_node");
  letbe::VisionReportCaptureNode node;
  if (!node.Init()) {
    return 1;
  }
  ros::spin();
  return 0;
}
