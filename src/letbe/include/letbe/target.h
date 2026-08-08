#pragma once

#include <map>
#include <vector>

#include <opencv2/opencv.hpp>

#include "letbe/runtime_config.h"
#include "letbe/top_face_refiner.h"
#include "letbe/types.h"

namespace letbe {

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
