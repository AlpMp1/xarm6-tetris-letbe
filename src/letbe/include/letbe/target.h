#pragma once

#include <map>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "letbe/runtime_config.h"
#include "letbe/top_face_refiner.h"
#include "letbe/types.h"

namespace letbe {

struct ManualTargetMetadata {
  bool has_raw_status_code = false;
  int raw_status_code = 0;
  bool has_status_code = false;
  int status_code = 0;
  bool has_updown = false;
  bool updown = false;
  // Anchored rectangle angle (degrees) exported from the automatic refinement.
  // The manual path reuses it so an untouched block keeps the exact automatic
  // orientation instead of re-deriving a jittery minAreaRect angle.
  bool has_rect_angle = false;
  double rect_angle = 0.0;
  // Exact automatic command anchors exported with a LabelMe draft.  When the
  // polygon hash still matches, the manual path reuses these values so an
  // untouched block is bit-for-bit equivalent to the automatic vision target.
  bool has_pick_point = false;
  cv::Point2d pick_point;
  bool has_yaw_rad = false;
  double yaw_rad = 0.0;
  bool has_polygon_hash = false;
  std::string polygon_hash;
};

std::string ManualTargetPolygonHash(const std::vector<cv::Point2d>& polygon);

// TargetDetector turns a binary mask into semantic piece objects.
//
// Important design choice:
// - This class only answers "what pieces do I see and where is the pick point?"
// - It does not know anything about ROS topics, services, or robot motion.
//
// That separation matters a lot in debugging:
// - if a piece is missed, we inspect TargetDetector / VisionPipeline
// - if a piece is seen but placed badly, we inspect calibration / motion
class TargetDetector {
 public:
  explicit TargetDetector(const VisionConfig& vision_config);
  TargetDetector(const VisionConfig& vision_config,
                 const StrategyConfig& strategy_config);

  std::map<PieceColor, std::vector<Target>> Detect(const cv::Mat& binary_mask,
                                                   cv::Mat* annotated) const;
  std::map<PieceColor, std::vector<Target>> Detect(const cv::Mat& binary_mask,
                                                   const cv::Mat& source_image,
                                                   cv::Mat* annotated,
                                                   cv::Mat* top_face_mask) const;
  bool CreateManualTarget(const std::vector<cv::Point2d>& polygon,
                          PieceColor color,
                          const ManualTargetMetadata& metadata,
                          Target* target,
                          std::vector<std::string>* warnings = nullptr) const;

 private:
  // Build one Target from one contour.
  // This function is where area/ration filtering and coded-piece decoding happen.
  bool CreateTargetFromContour(const cv::Mat& binary_mask,
                               const std::vector<cv::Point>& contour,
                               Target* target) const;
  // Warp a rotated contour into a normalized canonical image so that status bits and
  // pick points can be decoded in a shape-stable coordinate system.
  void SetCodeMat(const cv::Mat& binary_mask, Target* target) const;
  // Decode the 2x3 status pattern used by the old project to distinguish the five
  // coded middle pieces.
  bool DecodeStatus(Target* target) const;
  bool TryRefineTopFace(const cv::Mat& source_image,
                        const cv::Mat& binary_mask,
                        Target* target,
                        cv::Mat* top_face_mask) const;
  // Convert the piece-specific canonical pick points back into source image space.
  void ComputePickPoint(Target* target) const;
  void DrawRotatedRect(cv::Mat* image,
                       const cv::RotatedRect& rect,
                       const cv::Scalar& color) const;

  VisionConfig vision_config_;
  StrategyConfig strategy_config_;
  TopFaceRefiner top_face_refiner_;
};

}  // namespace letbe
