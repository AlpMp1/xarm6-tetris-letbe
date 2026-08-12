#include "letbe/dataset_frame_buffer.h"

namespace letbe {

void DatasetFrameBuffer::UpdateRaw(const cv::Mat& image,
                                   std::uint64_t generation,
                                   double received_at_sec) {
  if (image.empty()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  raw_ = image.clone();
  raw_generation_ = generation;
  raw_received_at_sec_ = received_at_sec;
  if (vision_generation_ != raw_generation_) {
    vision_.release();
    vision_generation_ = 0;
  }
}

void DatasetFrameBuffer::UpdateVision(const cv::Mat& annotated,
                                      std::uint64_t raw_generation) {
  if (annotated.empty()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (raw_.empty() || raw_generation != raw_generation_) {
    return;
  }
  vision_ = annotated.clone();
  vision_generation_ = raw_generation;
}

bool DatasetFrameBuffer::CloneRawForSave(
    DatasetFrameSnapshot* snapshot) const {
  if (snapshot == nullptr) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (raw_.empty()) {
    return false;
  }
  snapshot->image = raw_.clone();
  snapshot->generation = raw_generation_;
  snapshot->received_at_sec = raw_received_at_sec_;
  return true;
}

bool DatasetFrameBuffer::CloneRawPreview(cv::Mat* image) const {
  if (image == nullptr) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (raw_.empty()) {
    return false;
  }
  *image = raw_.clone();
  return true;
}

bool DatasetFrameBuffer::CloneVisionPreview(cv::Mat* image) const {
  if (image == nullptr) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (vision_.empty() || vision_generation_ != raw_generation_) {
    return false;
  }
  *image = vision_.clone();
  return true;
}

}  // namespace letbe

