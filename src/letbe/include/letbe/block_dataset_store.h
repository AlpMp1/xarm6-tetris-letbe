#pragma once

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "letbe/dataset_capture_record.h"

namespace letbe {

struct BlockDatasetStoreOptions {
  std::uintmax_t minimum_free_bytes = 1ULL << 30;
  std::size_t recent_limit = 20;
};

struct DatasetSaveMetadata {
  std::string captured_at_iso8601;
  std::int64_t captured_at_epoch_ms = 0;
  std::string timezone;
  std::string image_topic;
  int exposure = 0;
  int gain = 0;
  bool auto_exposure = false;
  int white_balance = 0;
  bool auto_white_balance = true;
  std::string note;
};

struct DatasetSaveResult {
  DatasetCaptureRecord record;
  std::filesystem::path image_path;
  std::filesystem::path metadata_path;
};

struct DatasetStoreStatus {
  bool opened = false;
  bool save_in_progress = false;
  std::filesystem::path root;
  std::size_t valid_count = 0;
  std::uint64_t next_id = 1;
  std::uintmax_t free_bytes = 0;
  std::vector<std::string> diagnostics;
};

class BlockDatasetStore {
 public:
  explicit BlockDatasetStore(BlockDatasetStoreOptions options);

  bool Open(const std::string& requested_root, std::string* error);
  bool Save(const cv::Mat& clean_rectified_bgr,
            const DatasetSaveMetadata& metadata,
            DatasetSaveResult* result, std::string* error);
  bool Trash(std::uint64_t id, std::string* error);

  std::vector<DatasetCaptureRecord> Recent() const;
  DatasetStoreStatus status() const;

 private:
  bool RewriteManifestLocked(std::string* error);

  BlockDatasetStoreOptions options_;
  mutable std::mutex mutex_;
  std::atomic<bool> save_in_progress_{false};
  DatasetStoreStatus status_;
  std::vector<DatasetCaptureRecord> active_records_;
};

}  // namespace letbe

