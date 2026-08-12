#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace letbe {

struct DatasetCaptureRecord {
  int schema_version = 1;
  std::uint64_t id = 0;
  std::string basename;
  std::string image_relative_path;
  std::string captured_at_iso8601;
  std::int64_t captured_at_epoch_ms = 0;
  std::string timezone;
  int width = 0;
  int height = 0;
  std::string encoding = "bgr8";
  std::string image_topic;
  int exposure = 0;
  int gain = 0;
  bool auto_exposure = false;
  int white_balance = 0;
  bool auto_white_balance = true;
  std::string note;
  std::string pixel_checksum_fnv1a64;
};

std::string BuildCaptureBasename(std::uint64_t id,
                                 const std::string& compact_timestamp);
std::string SerializeCaptureRecordJson(const DatasetCaptureRecord& record);
bool ParseCaptureRecordJson(const std::string& json,
                            DatasetCaptureRecord* record,
                            std::string* error);
std::string BuildManifestCsv(
    const std::vector<DatasetCaptureRecord>& active_records);
std::string Fnv1a64Pixels(const cv::Mat& image);

}  // namespace letbe

