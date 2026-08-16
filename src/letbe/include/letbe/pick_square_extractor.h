#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace letbe {
namespace calibration {

enum class PickTopFaceMethod {
  kRelative,
  kAbsolute,
};

enum class PickTopFaceBackend {
  kHsv,
  kYolo,
};

struct PickExtractorOptions {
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

  bool top_face_refine_enabled = true;
  PickTopFaceBackend top_face_backend = PickTopFaceBackend::kHsv;
  PickTopFaceMethod top_face_method = PickTopFaceMethod::kRelative;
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
};

struct PickDetection {
  std::string label;
  cv::Point2d center;
  cv::Point2d formal_pick_point;
  // Frame corners (4 points) of the coarse and top-face rectangles, so callers
  // (e.g. the LabelMe draft exporter) can draw the detected square frame.
  std::vector<cv::Point2f> coarse_corners;
  std::vector<cv::Point2f> top_corners;
  double coarse_area = 0.0;
  double top_area = 0.0;
  double top_area_ratio = 0.0;
  double ratio = 0.0;
  double top_v_threshold = -1.0;
  bool refined = false;
  bool used_rect_fallback = false;
};

struct PickExtractionResult {
  std::vector<PickDetection> detections;
  cv::Mat debug_image;
  cv::Mat formal_mask;
  cv::Mat top_mask;
  std::string warning;
};

bool ExtractPickSquares(const cv::Mat& bgr_image,
                        const PickExtractorOptions& options,
                        PickExtractionResult* result,
                        std::string* error);

bool SavePickExtractionToCsv(const std::filesystem::path& csv_path,
                             const PickExtractionResult& result,
                             std::string* error);

}  // namespace calibration
}  // namespace letbe
