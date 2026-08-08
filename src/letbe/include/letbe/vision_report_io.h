#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "letbe/types.h"

namespace letbe {
namespace vision_report_io {

struct SaveResult {
  std::filesystem::path directory;
  std::vector<std::filesystem::path> files;
};

std::string BuildTimestampDirectoryName();

bool SaveTopFaceDiagnostics(const std::filesystem::path& directory,
                            const VisionResult& result,
                            SaveResult* save_result,
                            std::string* error);

bool SaveImages(const std::filesystem::path& output_root,
                const VisionResult& result,
                const cv::Mat& fallback_raw,
                bool save_raw,
                const std::string& directory_name,
                SaveResult* save_result,
                std::string* error);

}  // namespace vision_report_io
}  // namespace letbe
