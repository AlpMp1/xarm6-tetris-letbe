#pragma once

#include <cstdint>
#include <mutex>

#include <opencv2/core.hpp>

namespace letbe {

struct DatasetFrameSnapshot {
  cv::Mat image;
  std::uint64_t generation = 0;
  double received_at_sec = 0.0;
};

class DatasetFrameBuffer {
 public:
  void UpdateRaw(const cv::Mat& image, std::uint64_t generation,
                 double received_at_sec);
  void UpdateVision(const cv::Mat& annotated, std::uint64_t raw_generation);

  bool CloneRawForSave(DatasetFrameSnapshot* snapshot) const;
  bool CloneRawPreview(cv::Mat* image) const;
  bool CloneVisionPreview(cv::Mat* image) const;

 private:
  mutable std::mutex mutex_;
  cv::Mat raw_;
  cv::Mat vision_;
  std::uint64_t raw_generation_ = 0;
  std::uint64_t vision_generation_ = 0;
  double raw_received_at_sec_ = 0.0;
};

}  // namespace letbe

