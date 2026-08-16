#pragma once

#include <opencv2/opencv.hpp>

#include "letbe/runtime_config.h"
#include "letbe/types.h"

namespace letbe {

class TopFaceRefiner {
 public:
  explicit TopFaceRefiner(const VisionConfig& config);

  TopFaceRefinement Refine(const cv::Mat& source_image,
                           const cv::Mat& binary_mask,
                           const cv::RotatedRect& coarse_rect,
                           PieceColor color) const;

 private:
  TopFaceRefinement RefineWithYolo(const cv::Mat& source_image,
                                   const cv::Mat& binary_mask,
                                   const cv::RotatedRect& coarse_rect,
                                   PieceColor color) const;

  VisionConfig config_;
};

}  // namespace letbe
