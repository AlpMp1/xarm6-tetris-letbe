#include <algorithm>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <ros/ros.h>

#include "letbe/replay_run_guard.h"
#include "letbe/runtime_config.h"
#include "letbe/vision_pipeline.h"
#include "letbe/vision_report_io.h"

namespace letbe {
namespace {

namespace fs = std::filesystem;

constexpr char kSummaryHeader[] =
    "input_path,total_targets,refinement_attempted,refinement_succeeded,"
    "refinement_failed,execution_ready,block_reason,output_directory";

struct SummaryRow {
  fs::path input_path;
  int total_targets = 0;
  int refinement_attempted = 0;
  int refinement_succeeded = 0;
  int refinement_failed = 0;
  bool execution_ready = false;
  std::string block_reason;
  fs::path output_directory;
};

bool IsReplayImage(const fs::path& path) {
  const std::string filename = path.filename().string();
  return filename == "00_raw.png" || filename == "01_raw_rectified.png";
}

bool IsSafeAscii(unsigned char ch) {
  return (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
         (ch >= '0' && ch <= '9') || ch == '-' || ch == '_' || ch == '.';
}

std::string EncodePathComponent(const std::string& component) {
  std::ostringstream encoded;
  encoded << std::uppercase << std::hex;
  for (unsigned char ch : component) {
    if (IsSafeAscii(ch)) {
      encoded << static_cast<char>(ch);
    } else {
      encoded << '%' << std::setw(2) << std::setfill('0')
              << static_cast<int>(ch);
    }
  }
  return encoded.str();
}

bool BuildOutputDirectoryName(const fs::path& input_root,
                              const fs::path& input_path,
                              fs::path* directory_name,
                              std::string* error) {
  if (directory_name == nullptr) {
    if (error != nullptr) {
      *error = "output directory pointer is null";
    }
    return false;
  }

  const fs::path relative = input_path.lexically_relative(input_root);
  if (relative.empty() || relative.is_absolute()) {
    if (error != nullptr) {
      *error = "input is not below input_root";
    }
    return false;
  }

  fs::path safe_parent;
  for (const fs::path& component : relative.parent_path()) {
    const std::string text = component.string();
    if (text.empty() || text == "." || text == "..") {
      if (error != nullptr) {
        *error = "unsafe relative parent component";
      }
      return false;
    }
    safe_parent /= EncodePathComponent(text);
  }
  if (safe_parent.empty()) {
    // '%' is always escaped in input components, so this root marker cannot
    // collide with a real relative parent directory.
    safe_parent = "%ROOT";
  }

  const std::string safe_stem = EncodePathComponent(relative.stem().string());
  if (safe_stem.empty()) {
    if (error != nullptr) {
      *error = "input filename has an empty stem";
    }
    return false;
  }

  *directory_name = safe_parent / safe_stem;
  if (directory_name->is_absolute()) {
    if (error != nullptr) {
      *error = "derived output directory is absolute";
    }
    return false;
  }
  return true;
}

std::string CsvEscape(const std::string& value) {
  if (value.find_first_of(",\"\n\r") == std::string::npos) {
    return value;
  }
  std::string escaped = "\"";
  for (char ch : value) {
    if (ch == '"') {
      escaped += "\"\"";
    } else {
      escaped += ch;
    }
  }
  escaped += '"';
  return escaped;
}

std::string ErrorReason(const std::string& stage, const std::string& detail) {
  return "ERROR:" + stage + ":" +
         (detail.empty() ? std::string("unspecified") : detail);
}

bool WriteSummaryRow(std::ofstream* summary, const SummaryRow& row) {
  if (summary == nullptr || !summary->is_open()) {
    return false;
  }
  *summary << CsvEscape(row.input_path.string()) << ',' << row.total_targets
           << ',' << row.refinement_attempted << ','
           << row.refinement_succeeded << ',' << row.refinement_failed << ','
           << (row.execution_ready ? "true" : "false") << ','
           << CsvEscape(row.block_reason) << ','
           << CsvEscape(row.output_directory.string()) << '\n';
  return static_cast<bool>(*summary);
}

bool CollectReplayImages(const fs::path& input_root,
                         std::vector<fs::path>* input_paths,
                         std::string* error) {
  if (input_paths == nullptr) {
    if (error != nullptr) {
      *error = "input path vector is null";
    }
    return false;
  }
  input_paths->clear();

  std::error_code ec;
  const bool exists = fs::exists(input_root, ec);
  if (ec) {
    if (error != nullptr) {
      *error = "failed to inspect input_root: " + ec.message();
    }
    return false;
  }
  if (!exists || !fs::is_directory(input_root, ec)) {
    if (ec) {
      if (error != nullptr) {
        *error = "failed to inspect input_root type: " + ec.message();
      }
      return false;
    }
    return true;
  }

  fs::recursive_directory_iterator iterator(input_root,
                                             fs::directory_options::none, ec);
  const fs::recursive_directory_iterator end;
  if (ec) {
    if (error != nullptr) {
      *error = "failed to traverse input_root: " + ec.message();
    }
    return false;
  }

  while (iterator != end) {
    std::error_code status_error;
    if (iterator->is_regular_file(status_error) &&
        IsReplayImage(iterator->path())) {
      input_paths->push_back(iterator->path().lexically_normal());
    }
    if (status_error) {
      if (error != nullptr) {
        *error = "failed to inspect input entry " + iterator->path().string() +
                 ": " + status_error.message();
      }
      return false;
    }

    iterator.increment(ec);
    if (ec) {
      if (error != nullptr) {
        *error = "failed while traversing input_root: " + ec.message();
      }
      return false;
    }
  }

  std::sort(input_paths->begin(), input_paths->end(),
            [](const fs::path& lhs, const fs::path& rhs) {
              return lhs.generic_string() < rhs.generic_string();
            });
  return true;
}

SummaryRow GateSummaryRow(const fs::path& input_path,
                          const fs::path& output_directory,
                          const VisionResult& result) {
  SummaryRow row;
  row.input_path = input_path;
  row.total_targets = result.gate.total_targets;
  row.refinement_attempted = result.gate.refinement_attempted;
  row.refinement_succeeded = result.gate.refinement_succeeded;
  row.refinement_failed = result.gate.refinement_failed;
  row.execution_ready = result.gate.ready;
  row.block_reason = result.gate.block_reason;
  row.output_directory = output_directory;
  return row;
}

int RunReplay(const fs::path& input_root,
              const fs::path& output_root,
              const VisionPipeline& pipeline) {
  std::string error;
  if (!replay::ValidateRunRoots(input_root, output_root, &error)) {
    ROS_ERROR_STREAM("invalid replay roots: " << error);
    return 1;
  }

  std::vector<fs::path> input_paths;
  if (!CollectReplayImages(input_root, &input_paths, &error)) {
    ROS_ERROR_STREAM(error);
    return 1;
  }

  std::error_code ec;
  fs::create_directories(output_root, ec);
  if (ec) {
    ROS_ERROR_STREAM("failed to create replay output root "
                     << output_root.string() << ": " << ec.message());
    return 1;
  }

  const fs::path summary_path = output_root / "replay_summary.csv";
  std::ofstream summary(summary_path);
  if (!summary.is_open()) {
    ROS_ERROR_STREAM("failed to open replay summary: " << summary_path.string());
    return 1;
  }
  summary << kSummaryHeader << '\n';
  if (!summary) {
    ROS_ERROR_STREAM("failed to write replay summary header: "
                     << summary_path.string());
    return 1;
  }

  if (input_paths.empty()) {
    summary.close();
    if (!summary) {
      ROS_ERROR_STREAM("failed to finalize replay summary: "
                       << summary_path.string());
      return 1;
    }
    ROS_WARN_STREAM("no 00_raw.png or 01_raw_rectified.png frames found under "
                    << input_root.string() << "; wrote header-only summary "
                    << summary_path.string());
    return 0;
  }

  int error_count = 0;
  for (std::size_t index = 0; index < input_paths.size(); ++index) {
    const fs::path& input_path = input_paths[index];
    fs::path directory_name;
    error.clear();
    if (!BuildOutputDirectoryName(input_root, input_path, &directory_name,
                                  &error)) {
      SummaryRow row;
      row.input_path = input_path;
      row.block_reason = ErrorReason("save", error);
      row.output_directory = output_root;
      ++error_count;
      ROS_WARN_STREAM("[" << (index + 1) << "/" << input_paths.size()
                           << "] unsafe output mapping for "
                           << input_path.string() << ": " << error);
      if (!WriteSummaryRow(&summary, row)) {
        ROS_ERROR_STREAM("failed to write replay summary row: "
                         << summary_path.string());
        return 1;
      }
      continue;
    }

    const fs::path intended_output = output_root / directory_name;
    ROS_INFO_STREAM("[" << (index + 1) << "/" << input_paths.size()
                         << "] input=" << input_path.string()
                         << " output=" << intended_output.string());

    SummaryRow row;
    row.input_path = input_path;
    row.output_directory = intended_output;

    cv::Mat frame;
    try {
      frame = cv::imread(input_path.string(), cv::IMREAD_COLOR);
    } catch (const cv::Exception& exception) {
      row.block_reason = ErrorReason("read", exception.what());
    } catch (const std::exception& exception) {
      row.block_reason = ErrorReason("read", exception.what());
    }
    if (row.block_reason.empty() && frame.empty()) {
      row.block_reason = ErrorReason("read", "imread returned empty image");
    }

    VisionResult result;
    if (row.block_reason.empty()) {
      try {
        error.clear();
        if (!pipeline.Process(frame, &result, &error)) {
          row.block_reason = ErrorReason("pipeline", error);
        }
      } catch (const cv::Exception& exception) {
        row.block_reason = ErrorReason("pipeline", exception.what());
      } catch (const std::exception& exception) {
        row.block_reason = ErrorReason("pipeline", exception.what());
      }
    }

    if (row.block_reason.empty()) {
      row = GateSummaryRow(input_path, intended_output, result);
      vision_report_io::SaveResult save_result;
      try {
        error.clear();
        if (!vision_report_io::SaveImages(
                output_root, result, frame, true, directory_name.generic_string(),
                &save_result, &error)) {
          row.execution_ready = false;
          row.block_reason = ErrorReason("save", error);
        } else {
          row.output_directory = save_result.directory;
        }
      } catch (const cv::Exception& exception) {
        row.execution_ready = false;
        row.block_reason = ErrorReason("save", exception.what());
      } catch (const std::exception& exception) {
        row.execution_ready = false;
        row.block_reason = ErrorReason("save", exception.what());
      }
    }

    const bool frame_error = row.block_reason.rfind("ERROR:", 0) == 0;
    if (frame_error) {
      ++error_count;
      ROS_WARN_STREAM("frame failed: input=" << input_path.string()
                                               << " reason="
                                               << row.block_reason);
    }
    if (!WriteSummaryRow(&summary, row)) {
      ROS_ERROR_STREAM("failed to write replay summary row: "
                       << summary_path.string());
      return 1;
    }
  }

  summary.close();
  if (!summary) {
    ROS_ERROR_STREAM("failed to finalize replay summary: "
                     << summary_path.string());
    return 1;
  }

  ROS_INFO_STREAM("replay complete: processed=" << input_paths.size()
                                                  << " errors=" << error_count
                                                  << " summary="
                                                  << summary_path.string());
  return 0;
}

bool AbsoluteNormalizedPath(const std::string& value,
                            fs::path* output,
                            std::string* error) {
  if (output == nullptr) {
    if (error != nullptr) {
      *error = "path output pointer is null";
    }
    return false;
  }
  if (value.empty()) {
    if (error != nullptr) {
      *error = "path parameter is empty";
    }
    return false;
  }
  std::error_code ec;
  const fs::path absolute = fs::absolute(fs::path(value), ec);
  if (ec) {
    if (error != nullptr) {
      *error = "failed to resolve absolute path: " + ec.message();
    }
    return false;
  }
  *output = absolute.lexically_normal();
  return true;
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  ros::init(argc, argv, "vision_top_face_replay_node");
  ros::NodeHandle private_nh("~");

  std::string input_root_parameter;
  std::string output_root_parameter;
  if (!private_nh.getParam("input_root", input_root_parameter) ||
      input_root_parameter.empty()) {
    ROS_ERROR("missing required private parameter: input_root");
    return 1;
  }
  if (!private_nh.getParam("output_root", output_root_parameter) ||
      output_root_parameter.empty()) {
    ROS_ERROR("missing required private parameter: output_root");
    return 1;
  }

  std::filesystem::path input_root;
  std::filesystem::path output_root;
  std::string error;
  if (!letbe::AbsoluteNormalizedPath(input_root_parameter, &input_root,
                                     &error)) {
    ROS_ERROR_STREAM("invalid input_root: " << error);
    return 1;
  }
  if (!letbe::AbsoluteNormalizedPath(output_root_parameter, &output_root,
                                     &error)) {
    ROS_ERROR_STREAM("invalid output_root: " << error);
    return 1;
  }
  ROS_INFO_STREAM("offline top-face replay: input_root=" << input_root.string()
                                                          << " output_root="
                                                          << output_root.string());

  letbe::AppConfig config;
  if (!letbe::LoadConfig(private_nh, &config, &error)) {
    ROS_ERROR_STREAM("failed to load config: " << error);
    return 1;
  }
  letbe::VisionPipeline pipeline(config);
  if (!pipeline.Initialize(&error)) {
    ROS_ERROR_STREAM("failed to initialize vision pipeline: " << error);
    return 1;
  }

  return letbe::RunReplay(input_root, output_root, pipeline);
}
