#include "letbe/target.h"

#include <algorithm>
#include <cstdint>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace letbe {
namespace {

// Decode the 2x3 binary status code into physical color names.
const std::unordered_map<int, PieceColor> kColorStatus = {
    {39, PieceColor::PURPLE}, {57, PieceColor::PURPLE}, {60, PieceColor::YELLOW},
    {15, PieceColor::YELLOW}, {30, PieceColor::GREEN},  {51, PieceColor::BLUE},
    {58, PieceColor::BROWN},  {23, PieceColor::BROWN}};

const std::unordered_map<int, bool> kStatusOrientation = {
    {39, true}, {57, false}, {60, false}, {15, true},
    {51, false}, {30, false}, {58, false}, {23, true}};

int HammingDistance6(int lhs, int rhs) {
  int value = (lhs ^ rhs) & 0x3f;
  int count = 0;
  while (value != 0) {
    count += value & 1;
    value >>= 1;
  }
  return count;
}

bool ResolveStatusCode(int observed_code,
                       const VisionConfig& config,
                       int* resolved_code,
                       bool* repaired) {
  if (resolved_code == nullptr || repaired == nullptr) {
    return false;
  }
  *resolved_code = observed_code;
  *repaired = false;

  if (kColorStatus.find(observed_code) != kColorStatus.end()) {
    return true;
  }
  if (!config.code_decode_repair_enabled ||
      config.code_decode_max_hamming_distance <= 0) {
    return false;
  }

  int best_code = 0;
  int best_distance = 7;
  int best_count = 0;
  for (const auto& entry : kColorStatus) {
    const int distance = HammingDistance6(observed_code, entry.first);
    if (distance < best_distance) {
      best_distance = distance;
      best_code = entry.first;
      best_count = 1;
    } else if (distance == best_distance) {
      ++best_count;
    }
  }
  if (best_distance <= config.code_decode_max_hamming_distance &&
      best_count == 1) {
    *resolved_code = best_code;
    *repaired = true;
    return true;
  }
  return false;
}

bool StableReferenceEnabledForColor(const StrategyConfig& config,
                                    PieceColor color) {
  if (config.reference_point_mode != ReferencePointMode::kStable) {
    return false;
  }
  switch (color) {
    case PieceColor::ORANGE:
      return config.stable_orange_enabled;
    case PieceColor::RED:
      return config.stable_red_enabled;
    case PieceColor::YELLOW:
      return config.stable_yellow_enabled;
    case PieceColor::PURPLE:
      return config.stable_purple_enabled;
    case PieceColor::GREEN:
      return config.stable_green_enabled;
    case PieceColor::BLUE:
      return config.stable_blue_enabled;
    case PieceColor::BROWN:
      return config.stable_brown_enabled;
    default:
      return false;
  }
}

bool ProjectCodePoint(const Target& target,
                      const cv::Point2d& code_point,
                      cv::Point2d* image_point) {
  if (image_point == nullptr || target.code_to_src.empty()) {
    return false;
  }
  const cv::Mat pos =
      target.code_to_src *
      cv::Mat(cv::Vec3d(code_point.x, code_point.y, 1.0), CV_64F);
  *image_point = cv::Point2d(pos.at<double>(0, 0), pos.at<double>(1, 0));
  return true;
}

cv::Point2d ConfigPoint(const std::array<double, 2>& point) {
  return cv::Point2d(point[0], point[1]);
}

bool IsCodedColor(PieceColor color) {
  switch (color) {
    case PieceColor::YELLOW:
    case PieceColor::PURPLE:
    case PieceColor::GREEN:
    case PieceColor::BLUE:
    case PieceColor::BROWN:
      return true;
    default:
      return false;
  }
}

// Sample the 2x3 occupancy grid of a canonical 300x200 code image.  Each coded
// piece is a tetromino, so the returned 6-bit pattern is exactly the block's
// shape occupancy: which unit cells of the 2-row x 3-col grid the top face
// covers.  The automatic pipeline decodes the binary mask this way; a manual
// polygon warped into the same code space decodes the same way.
int SampleStatusCode(const cv::Mat& code_mat, const VisionConfig& config) {
  int code = 0;
  int bit_index = 0;
  const int margin = std::max(0, std::min(49, config.code_sample_margin_px));
  const int sample_size = std::max(1, 100 - 2 * margin);
  const double min_on_ratio = std::max(
      0.0, std::min(1.0, config.code_sample_min_on_ratio));
  for (int y = 0; y < 200; y += 100) {
    for (int x = 0; x < 300; x += 100) {
      const cv::Rect roi(x + margin, y + margin, sample_size, sample_size);
      const double on_pixels =
          cv::sum(cv::Mat(code_mat, roi))[0] / 255.0;
      const double on_ratio =
          on_pixels / static_cast<double>(roi.width * roi.height);
      if (on_ratio >= min_on_ratio) {
        code |= 1 << bit_index;
      }
      ++bit_index;
    }
  }
  return code;
}

bool LegacyCanonicalPickPoint(const StrategyConfig& config,
                              const Target& target,
                              cv::Point2d* point) {
  if (point == nullptr) {
    return false;
  }
  if (target.color == PieceColor::PURPLE) {
    *point = target.updown
                 ? ConfigPoint(config.legacy_pick_purple_updown_true)
                 : ConfigPoint(config.legacy_pick_purple_updown_false);
    return true;
  }
  if (target.color == PieceColor::YELLOW) {
    *point = target.updown
                 ? ConfigPoint(config.legacy_pick_yellow_updown_true)
                 : ConfigPoint(config.legacy_pick_yellow_updown_false);
    return true;
  }
  if (target.color == PieceColor::BLUE) {
    *point = ConfigPoint(config.legacy_pick_blue);
    return true;
  }
  if (target.color == PieceColor::GREEN) {
    *point = ConfigPoint(config.legacy_pick_green);
    return true;
  }
  if (target.color == PieceColor::ORANGE) {
    *point = ConfigPoint(config.legacy_pick_orange);
    return true;
  }
  if (target.color == PieceColor::BROWN) {
    *point = target.updown
                 ? ConfigPoint(config.legacy_pick_brown_updown_true)
                 : ConfigPoint(config.legacy_pick_brown_updown_false);
    return true;
  }
  if (target.color == PieceColor::RED) {
    *point = ConfigPoint(config.legacy_pick_red);
    return true;
  }
  return false;
}

bool FindLongEdgeMiddleCodeCell(int status_code, cv::Point2d* point) {
  if (point == nullptr) {
    return false;
  }
  struct Cell {
    int col = 0;
    int row = 0;
  };
  std::vector<Cell> occupied;
  occupied.reserve(4);
  int bit_index = 0;
  for (int row = 0; row < 2; ++row) {
    for (int col = 0; col < 3; ++col) {
      if ((status_code & (1 << bit_index)) != 0) {
        occupied.push_back(Cell{col, row});
      }
      ++bit_index;
    }
  }
  if (occupied.size() != 4) {
    return false;
  }

  for (int row = 0; row < 2; ++row) {
    int count = 0;
    for (const Cell& cell : occupied) {
      if (cell.row == row) {
        ++count;
      }
    }
    if (count == 3) {
      *point = cv::Point2d(150.0, row * 100.0 + 50.0);
      return true;
    }
  }

  for (int col = 0; col < 3; ++col) {
    int count = 0;
    for (const Cell& cell : occupied) {
      if (cell.col == col) {
        ++count;
      }
    }
    if (count == 3) {
      *point = cv::Point2d(col * 100.0 + 50.0, 100.0);
      return true;
    }
  }
  return false;
}

bool StableCanonicalPickPoint(const StrategyConfig& config,
                              const Target& target,
                              cv::Point2d* point) {
  if (point == nullptr) {
    return false;
  }
  if (target.color == PieceColor::ORANGE) {
    *point = ConfigPoint(config.stable_pick_orange);
    return true;
  }
  if (target.color == PieceColor::RED) {
    *point = ConfigPoint(config.stable_pick_red);
    return true;
  }
  if (target.color == PieceColor::GREEN ||
      target.color == PieceColor::BLUE ||
      target.color == PieceColor::BROWN) {
    *point = cv::Point2d(150.0, 100.0);
    return true;
  }
  if (target.color == PieceColor::YELLOW ||
      target.color == PieceColor::PURPLE) {
    if (!FindLongEdgeMiddleCodeCell(target.status_code, point)) {
      return false;
    }
    const std::array<double, 2>& offset =
        target.color == PieceColor::YELLOW
            ? config.stable_pick_yellow_offset
            : config.stable_pick_purple_offset;
    point->x += offset[0];
    point->y += offset[1];
    return true;
  }
  return false;
}

}  // namespace

std::string ManualTargetPolygonHash(const std::vector<cv::Point2d>& polygon) {
  std::uint64_t hash = 1469598103934665603ULL;
  const auto mix = [&](std::int64_t value) {
    std::uint64_t word = static_cast<std::uint64_t>(value);
    for (int i = 0; i < 8; ++i) {
      hash ^= (word & 0xffU);
      hash *= 1099511628211ULL;
      word >>= 8;
    }
  };
  mix(static_cast<std::int64_t>(polygon.size()));
  for (const cv::Point2d& point : polygon) {
    // LabelMe may round-trip JSON doubles through text, so hash centipixels
    // instead of raw binary doubles.  That still changes on any intentional
    // vertex edit while staying stable across harmless serialization noise.
    mix(static_cast<std::int64_t>(std::llround(point.x * 100.0)));
    mix(static_cast<std::int64_t>(std::llround(point.y * 100.0)));
  }
  std::ostringstream out;
  out << std::hex << std::setw(16) << std::setfill('0') << hash;
  return out.str();
}

TargetDetector::TargetDetector(const VisionConfig& vision_config)
    : TargetDetector(vision_config, StrategyConfig()) {}

TargetDetector::TargetDetector(const VisionConfig& vision_config,
                               const StrategyConfig& strategy_config)
    : vision_config_(vision_config),
      strategy_config_(strategy_config),
      top_face_refiner_(vision_config) {}

std::map<PieceColor, std::vector<Target>> TargetDetector::Detect(const cv::Mat& binary_mask,
                                                                 cv::Mat* annotated) const {
  return Detect(binary_mask, cv::Mat(), annotated, nullptr);
}

std::map<PieceColor, std::vector<Target>> TargetDetector::Detect(
    const cv::Mat& binary_mask,
    const cv::Mat& source_image,
    cv::Mat* annotated,
    cv::Mat* top_face_mask) const {
  std::map<PieceColor, std::vector<Target>> result;
  std::vector<std::vector<cv::Point>> contours;
  std::vector<cv::Vec4i> hierarchy;
  cv::findContours(binary_mask.clone(), contours, hierarchy, cv::RETR_TREE, cv::CHAIN_APPROX_NONE);

  for (const auto& contour : contours) {
    Target target;
    if (!CreateTargetFromContour(binary_mask, contour, &target)) {
      continue;
    }
    if (!source_image.empty()) {
      TryRefineTopFace(source_image, binary_mask, &target, top_face_mask);
    }
    result[target.color].push_back(target);

    if (annotated != nullptr) {
      if (target.top_face.attempted) {
        DrawRotatedRect(annotated, target.coarse_rect, cv::Scalar(0, 128, 255));
        if (target.top_face.success) {
          DrawRotatedRect(annotated, target.rect, cv::Scalar(255, 255, 0));
        } else {
          DrawRotatedRect(annotated, target.coarse_rect, cv::Scalar(0, 0, 255));
        }
      } else {
        DrawRotatedRect(annotated, target.rect, cv::Scalar(255, 255, 255));
      }
      // Only the final pick point is drawn.  The legacy/stable reference that
      // was not selected used to be shown as a small secondary circle, which
      // read as "two pick points"; operators now rely on the single final dot.
      if (!target.top_face.attempted || target.top_face.success) {
        cv::circle(*annotated, target.pick_point,
                   target.top_face.success
                       ? 6
                       : (target.stable_pick_point_selected ? 6 : 5),
                   target.top_face.success
                       ? cv::Scalar(0, 0, 255)
                       : (target.stable_pick_point_selected
                              ? cv::Scalar(0, 0, 255)
                              : cv::Scalar(255, 255, 255)),
                   -1, cv::LINE_AA);
      }
      std::string top_face_suffix;
      if (target.top_face.success) {
        top_face_suffix = ":TF";
      } else if (target.top_face.attempted) {
        top_face_suffix =
            std::string(":TF_FAIL:") + ToCString(target.top_face.failure_code);
      }
      cv::putText(*annotated,
	                  PieceColorToString(target.color) +
	                      (target.stable_pick_point_selected ? ":S" : ":L") +
	                      (target.status_code_repaired ? ":CR" : "") +
	                      top_face_suffix,
                  target.rect.center + cv::Point2f(5.0f, -5.0f),
                  cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(255, 255, 255), 1,
                  cv::LINE_AA);
    }
  }
  return result;
}

bool TargetDetector::CreateManualTarget(
    const std::vector<cv::Point2d>& polygon,
    PieceColor color,
    const ManualTargetMetadata& metadata,
    Target* target,
    std::vector<std::string>* warnings) const {
  if (target == nullptr || polygon.size() < 3 ||
      color == PieceColor::WHITE || color == PieceColor::UNKNOWN) {
    return false;
  }

  std::vector<cv::Point2f> points;
  points.reserve(polygon.size());
  for (const cv::Point2d& point : polygon) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      return false;
    }
    points.emplace_back(static_cast<float>(point.x),
                        static_cast<float>(point.y));
  }
  const bool anchor_matches =
      !metadata.has_polygon_hash ||
      metadata.polygon_hash == ManualTargetPolygonHash(polygon);

  Target manual;
  manual.rect = cv::minAreaRect(points);
  if (manual.rect.size.width <= 1e-6 || manual.rect.size.height <= 1e-6) {
    return false;
  }
  // When the automatic refinement exported an anchored rectangle angle AND the
  // operator did not actually move this polygon, reuse that angle: rebuilding
  // the rectangle along the exact automatic axis keeps an untouched block from
  // drifting (minAreaRect jitters for non-convex L/T/Z/S pieces).  If the
  // polygon changed enough that its minAreaRect angle moved, honour the edit
  // and keep the freshly-derived angle instead of locking to the stale one.
  if (metadata.has_rect_angle) {
    // Angle difference modulo 90 degrees: a rectangle is unchanged when its
    // RotatedRect angle shifts by 90 deg (only the width/height swap).
    double delta = std::fmod(std::abs(manual.rect.angle -
                                      static_cast<float>(metadata.rect_angle)),
                             90.0);
    if (delta > 45.0) {
      delta = 90.0 - delta;
    }
    const bool untouched = delta <= 3.0;
    if (untouched) {
      const double angle_rad = metadata.rect_angle * CV_PI / 180.0;
      const cv::Point2d width_axis(std::cos(angle_rad), std::sin(angle_rad));
      const cv::Point2d height_axis(-width_axis.y, width_axis.x);
      double min_width = std::numeric_limits<double>::infinity();
      double max_width = -std::numeric_limits<double>::infinity();
      double min_height = std::numeric_limits<double>::infinity();
      double max_height = -std::numeric_limits<double>::infinity();
      for (const cv::Point2f& point : points) {
        const cv::Point2d value(point.x, point.y);
        const double w = value.dot(width_axis);
        const double h = value.dot(height_axis);
        min_width = std::min(min_width, w);
        max_width = std::max(max_width, w);
        min_height = std::min(min_height, h);
        max_height = std::max(max_height, h);
      }
      const double center_width = 0.5 * (min_width + max_width);
      const double center_height = 0.5 * (min_height + max_height);
      const cv::Point2d center =
          center_width * width_axis + center_height * height_axis;
      manual.rect = cv::RotatedRect(
          cv::Point2f(static_cast<float>(center.x),
                      static_cast<float>(center.y)),
          cv::Size2f(static_cast<float>(max_width - min_width),
                     static_cast<float>(max_height - min_height)),
          static_cast<float>(metadata.rect_angle));
    }
  }
  manual.coarse_rect = manual.rect;
  manual.color = color;
  manual.raw_status_code =
      metadata.has_raw_status_code ? metadata.raw_status_code : 0;
  manual.status_code = metadata.has_status_code ? metadata.status_code : 0;
  manual.updown = metadata.has_updown ? metadata.updown : false;

  cv::Mat code_mask = cv::Mat::zeros(cv::Size(640, 480), CV_8UC1);
  const cv::Rect bounds = cv::boundingRect(points);
  const int width = std::max(1, bounds.x + bounds.width + 8);
  const int height = std::max(1, bounds.y + bounds.height + 8);
  if (width > code_mask.cols || height > code_mask.rows) {
    code_mask = cv::Mat::zeros(cv::Size(width, height), CV_8UC1);
  }
  // Fill the user's polygon into the mask so SetCodeMat warps the real top-face
  // silhouette into the canonical 300x200 code space.  For the five coded
  // pieces the 2x3 occupancy pattern IS the block's status code (every coded
  // piece is a tetromino), so a manual polygon decodes exactly like the
  // automatic pipeline decodes the binary mask -- including the 180-degree
  // updown flip that this function previously dropped.
  std::vector<cv::Point> polygon_int;
  polygon_int.reserve(points.size());
  for (const cv::Point2f& point : points) {
    polygon_int.emplace_back(cvRound(point.x), cvRound(point.y));
  }
  cv::fillPoly(code_mask,
               std::vector<std::vector<cv::Point>>{polygon_int},
               cv::Scalar(255));
  SetCodeMat(code_mask, &manual);

  // Decode the polygon occupancy strictly (no Hamming repair).  A shape that
  // does not match the labeled color must block execution through the vision
  // gate instead of silently guessing an orientation.
  bool orientation_ok = true;
  TopFaceFailureCode orientation_failure = TopFaceFailureCode::kNone;
  std::string orientation_detail;
  if (IsCodedColor(color)) {
    const int observed_code = SampleStatusCode(manual.code_mat, vision_config_);
    const auto status_it = kColorStatus.find(observed_code);
    if (status_it != kColorStatus.end() && status_it->second == color) {
      manual.raw_status_code = observed_code;
      manual.status_code = observed_code;
      manual.updown = kStatusOrientation.at(observed_code);
      if (manual.updown) {
        manual.yaw += CV_PI;
      }
    } else if (status_it != kColorStatus.end()) {
      orientation_ok = false;
      orientation_failure = TopFaceFailureCode::kCodeMismatch;
      orientation_detail =
          "manual polygon occupancy code=" + std::to_string(observed_code) +
          " decodes as " + PieceColorToString(status_it->second) +
          " but the shape is labeled " + PieceColorToString(color) +
          " (metadata letbe_status=" + std::to_string(manual.status_code) +
          ", letbe_updown=" + (manual.updown ? "true" : "false") + ")";
    } else {
      orientation_ok = false;
      orientation_failure = TopFaceFailureCode::kCodeDecodeFailed;
      orientation_detail =
          "manual polygon occupancy code=" + std::to_string(observed_code) +
          " is not a valid coded-piece shape (metadata letbe_status=" +
          std::to_string(manual.status_code) + ", letbe_updown=" +
          (manual.updown ? "true" : "false") + ")";
    }
    if (!orientation_ok && warnings != nullptr) {
      warnings->push_back(PieceColorToString(color) + ": " +
                          orientation_detail);
    }
  }

  ComputePickPoint(&manual);
  if (anchor_matches && metadata.has_pick_point) {
    manual.legacy_pick_point = metadata.pick_point;
    manual.stable_pick_point = metadata.pick_point;
    manual.pick_point = metadata.pick_point;
    manual.stable_pick_point_available = true;
    manual.stable_pick_point_selected = true;
  }
  if (anchor_matches && metadata.has_yaw_rad &&
      std::isfinite(metadata.yaw_rad)) {
    manual.yaw = metadata.yaw_rad;
    while (manual.yaw > CV_PI) {
      manual.yaw -= 2.0 * CV_PI;
    }
    while (manual.yaw <= -CV_PI) {
      manual.yaw += 2.0 * CV_PI;
    }
  }
  if (!std::isfinite(manual.pick_point.x) ||
      !std::isfinite(manual.pick_point.y) ||
      (std::abs(manual.pick_point.x) < 1e-9 &&
       std::abs(manual.pick_point.y) < 1e-9)) {
    manual.legacy_pick_point = manual.rect.center;
    manual.stable_pick_point = manual.rect.center;
    manual.pick_point = manual.rect.center;
    manual.stable_pick_point_available = false;
    manual.stable_pick_point_selected = false;
  }
  manual.top_face.attempted = true;
  manual.top_face.success = orientation_ok;
  manual.top_face.failure_code = orientation_failure;
  manual.top_face.failure_detail = orientation_detail;
  manual.top_face.refined_rect = manual.rect;
  manual.top_face.refined_raw_status_code = manual.raw_status_code;
  manual.top_face.refined_status_code = manual.status_code;
  manual.top_face.refined_updown = manual.updown;
  manual.top_face.refined_yaw_rad = manual.yaw;
  manual.top_face_refined = orientation_ok;

  *target = manual;
  return true;
}

bool TargetDetector::CreateTargetFromContour(const cv::Mat& binary_mask,
                                             const std::vector<cv::Point>& contour,
                                             Target* target) const {
  if (target == nullptr || contour.size() <= 6) {
    return false;
  }
  const cv::Rect contour_bounds = cv::boundingRect(contour);
  if (contour_bounds.x <= 0 || contour_bounds.y <= 0 ||
      contour_bounds.x + contour_bounds.width >= binary_mask.cols ||
      contour_bounds.y + contour_bounds.height >= binary_mask.rows) {
    return false;
  }
  const cv::RotatedRect rect = cv::minAreaRect(contour);
  const double height = rect.size.height;
  const double width = rect.size.width;
  if (height <= 1e-6 || width <= 1e-6) {
    return false;
  }

  const double ratio = std::max(height, width) / std::min(height, width);
  const double area = rect.size.area();
  if (area < vision_config_.contour_min_area || area > vision_config_.contour_max_area) {
    return false;
  }

  target->rect = rect;
  target->coarse_rect = rect;
  if (ratio >= vision_config_.square_ratio_min && ratio <= vision_config_.square_ratio_max) {
    target->color = PieceColor::ORANGE;
  } else if (ratio >= vision_config_.line_ratio_min && ratio <= vision_config_.line_ratio_max) {
    target->color = PieceColor::RED;
  } else if (ratio >= vision_config_.coded_ratio_min && ratio <= vision_config_.coded_ratio_max) {
    target->color = PieceColor::WHITE;
  } else {
    return false;
  }

  SetCodeMat(binary_mask, target);

  if (target->color == PieceColor::WHITE) {
    if (!DecodeStatus(target)) {
      return false;
    }
    const auto orientation_it = kStatusOrientation.find(target->status_code);
    if (orientation_it == kStatusOrientation.end()) {
      return false;
    }
    target->updown = orientation_it->second;
    if (target->updown) {
      target->yaw += CV_PI;
    }
  }

  ComputePickPoint(target);
  return target->color != PieceColor::WHITE && target->color != PieceColor::UNKNOWN;
}

void TargetDetector::SetCodeMat(const cv::Mat& binary_mask, Target* target) const {
  int output_height = 200;
  int output_width = 300;
  if (target->color == PieceColor::RED) {
    output_height = 100;
    output_width = 400;
  } else if (target->color == PieceColor::ORANGE) {
    output_height = 200;
    output_width = 200;
  }

  cv::Point2f points[4];
  target->rect.points(points);

  cv::Point2f src_points[3];
  if (target->rect.size.height < target->rect.size.width) {
    target->yaw = -std::abs(target->rect.angle) * CV_PI / 180.0;
    src_points[0] = points[0];
    src_points[1] = points[1];
    src_points[2] = points[2];
  } else {
    target->yaw = (90.0 - std::abs(target->rect.angle)) * CV_PI / 180.0;
    src_points[0] = points[1];
    src_points[1] = points[2];
    src_points[2] = points[3];
  }

  const cv::Point2f dst_points[3] = {cv::Point2f(0.0f, static_cast<float>(output_height)),
                                     cv::Point2f(0.0f, 0.0f),
                                     cv::Point2f(static_cast<float>(output_width), 0.0f)};
  target->src_to_code = cv::getAffineTransform(src_points, dst_points);
  target->code_to_src = cv::getAffineTransform(dst_points, src_points);
  cv::warpAffine(binary_mask, target->code_mat, target->src_to_code,
                 cv::Size(output_width, output_height));
}

bool TargetDetector::DecodeStatus(Target* target) const {
  if (target == nullptr) {
    return false;
  }
  target->raw_status_code = SampleStatusCode(target->code_mat, vision_config_);
  const int code = target->raw_status_code;
  int resolved_code = 0;
  bool repaired = false;
  if (!ResolveStatusCode(code, vision_config_, &resolved_code, &repaired)) {
    return false;
  }
  target->status_code = resolved_code;
  target->status_code_repaired = repaired;
  const auto it = kColorStatus.find(resolved_code);
  if (it == kColorStatus.end()) {
    return false;
  }
  target->color = it->second;
  return true;
}

bool TargetDetector::TryRefineTopFace(const cv::Mat& source_image,
                                      const cv::Mat& binary_mask,
                                      Target* target,
                                      cv::Mat* top_face_mask) const {
  if (target == nullptr) {
    return false;
  }
  target->top_face_refined = target->top_face.success;
  if (source_image.empty() || !vision_config_.top_face_refine.enabled) {
    return false;
  }

  const PieceColor coarse_color = target->color;
  const int coarse_raw = target->raw_status_code;
  const int coarse_status = target->status_code;
  const bool coarse_updown = target->updown;
  const double coarse_yaw = target->yaw;

  target->top_face = top_face_refiner_.Refine(
      source_image, binary_mask, target->rect, target->color);
  target->top_face.coarse_raw_status_code = coarse_raw;
  target->top_face.coarse_status_code = coarse_status;
  target->top_face.coarse_updown = coarse_updown;
  target->top_face.coarse_yaw_rad = coarse_yaw;
  target->top_face_refined = target->top_face.success;
  if (!target->top_face.success) {
    return false;
  }

  Target refined = *target;
  refined.rect = refined.top_face.refined_rect;
  SetCodeMat(binary_mask, &refined);

  const auto fail = [&](TopFaceFailureCode code,
                        const std::string& detail) {
    refined.top_face.success = false;
    refined.top_face.failure_code = code;
    refined.top_face.failure_detail = detail;
    refined.top_face.coarse_raw_status_code = coarse_raw;
    refined.top_face.coarse_status_code = coarse_status;
    refined.top_face.coarse_updown = coarse_updown;
    refined.top_face.coarse_yaw_rad = coarse_yaw;
    refined.top_face.refined_raw_status_code = refined.raw_status_code;
    refined.top_face.refined_status_code = refined.status_code;
    refined.top_face.refined_updown = refined.updown;
    refined.top_face.refined_yaw_rad = refined.yaw;
    refined.top_face.yaw_shift_rad = refined.yaw - coarse_yaw;
    target->top_face = refined.top_face;
    target->top_face_refined = target->top_face.success;
    return false;
  };

  if (IsCodedColor(coarse_color)) {
    refined.raw_status_code = 0;
    refined.status_code = 0;
    refined.status_code_repaired = false;
    if (!DecodeStatus(&refined)) {
      return fail(TopFaceFailureCode::kCodeDecodeFailed,
                  "formal binary mask could not be decoded at refined geometry");
    }
    const auto orientation_it = kStatusOrientation.find(refined.status_code);
    if (orientation_it == kStatusOrientation.end()) {
      return fail(TopFaceFailureCode::kCodeDecodeFailed,
                  "decoded status has no orientation");
    }
    refined.updown = orientation_it->second;
    if (refined.updown) {
      refined.yaw += CV_PI;
    }
    if (refined.color != coarse_color ||
        refined.status_code != coarse_status ||
        refined.updown != coarse_updown) {
      return fail(TopFaceFailureCode::kCodeMismatch,
                  "refined identity does not match coarse identity");
    }
  } else {
    refined.color = coarse_color;
    refined.raw_status_code = coarse_raw;
    refined.status_code = coarse_status;
    refined.updown = coarse_updown;
  }

  refined.legacy_pick_point = cv::Point2d();
  refined.stable_pick_point = cv::Point2d();
  refined.pick_point = cv::Point2d();
  refined.stable_pick_point_available = false;
  refined.stable_pick_point_selected = false;
  ComputePickPoint(&refined);
  if (refined.pick_point.x == 0.0 && refined.pick_point.y == 0.0) {
    return fail(TopFaceFailureCode::kInvalidInput,
                "pick point could not be recomputed from refined geometry");
  }

  refined.top_face.coarse_raw_status_code = coarse_raw;
  refined.top_face.coarse_status_code = coarse_status;
  refined.top_face.coarse_updown = coarse_updown;
  refined.top_face.coarse_yaw_rad = coarse_yaw;
  refined.top_face.refined_raw_status_code = refined.raw_status_code;
  refined.top_face.refined_status_code = refined.status_code;
  refined.top_face.refined_updown = refined.updown;
  refined.top_face.refined_yaw_rad = refined.yaw;
  refined.top_face.yaw_shift_rad = refined.yaw - coarse_yaw;
  refined.top_face.success = true;
  refined.top_face.failure_code = TopFaceFailureCode::kNone;
  refined.top_face.failure_detail.clear();
  refined.top_face_refined = true;

  if (top_face_mask != nullptr && !top_face_mask->empty() &&
      top_face_mask->type() == CV_8UC1 &&
      top_face_mask->size() == binary_mask.size() &&
      !refined.top_face.refined_mask_roi.empty()) {
    cv::Mat destination = (*top_face_mask)(refined.top_face.roi);
    cv::bitwise_or(destination, refined.top_face.refined_mask_roi, destination);
  }

  *target = refined;
  return true;
}

void TargetDetector::ComputePickPoint(Target* target) const {
  if (target == nullptr) {
    return;
  }
  cv::Point2d legacy_code_point;
  if (!LegacyCanonicalPickPoint(strategy_config_, *target, &legacy_code_point)) {
    return;
  }
  if (!ProjectCodePoint(*target, legacy_code_point, &target->legacy_pick_point)) {
    return;
  }

  cv::Point2d stable_code_point;
  target->stable_pick_point_available =
      StableCanonicalPickPoint(strategy_config_, *target, &stable_code_point) &&
      ProjectCodePoint(*target, stable_code_point, &target->stable_pick_point);

  target->stable_pick_point_selected =
      target->stable_pick_point_available &&
      StableReferenceEnabledForColor(strategy_config_, target->color);
  if (target->stable_pick_point_selected) {
    target->pick_point = target->stable_pick_point;
  } else {
    target->pick_point = target->legacy_pick_point;
  }
}

void TargetDetector::DrawRotatedRect(cv::Mat* image,
                                     const cv::RotatedRect& rect,
                                     const cv::Scalar& color) const {
  if (image == nullptr) {
    return;
  }
  cv::Point2f points[4];
  rect.points(points);
  for (int i = 0; i < 4; ++i) {
    cv::line(*image, points[i], points[(i + 1) % 4], color, 2);
  }
}

}  // namespace letbe
