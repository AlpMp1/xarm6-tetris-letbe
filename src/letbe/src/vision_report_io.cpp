#include "letbe/vision_report_io.h"

#include <algorithm>
#include <chrono>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace letbe {
namespace vision_report_io {
namespace {

std::string BoolText(bool value) {
  return value ? "true" : "false";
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

std::string Pad3(int value) {
  std::ostringstream out;
  out << std::setw(3) << std::setfill('0') << value;
  return out.str();
}

double RadToDeg(double radians) {
  return radians * 180.0 / CV_PI;
}

struct PickSafety {
  double edge_distance_px = 0.0;
  double edge_distance_short_side_ratio = 0.0;
};

PickSafety MeasurePickSafety(const Target& target) {
  PickSafety safety;
  const cv::Mat& mask = target.top_face.refined_mask_roi;
  const double short_side = std::min(
      target.top_face.refined_rect.size.width,
      target.top_face.refined_rect.size.height);
  if (mask.empty() || mask.type() != CV_8UC1 || short_side <= 0.0) {
    return safety;
  }

  const cv::Point local(
      cvRound(target.pick_point.x - target.top_face.roi.x),
      cvRound(target.pick_point.y - target.top_face.roi.y));
  if (local.x < 0 || local.y < 0 || local.x >= mask.cols ||
      local.y >= mask.rows || mask.at<unsigned char>(local) == 0) {
    return safety;
  }

  cv::Mat padded;
  cv::copyMakeBorder(mask, padded, 1, 1, 1, 1, cv::BORDER_CONSTANT,
                     cv::Scalar(0));
  cv::Mat distance;
  cv::distanceTransform(padded, distance, cv::DIST_L2,
                        cv::DIST_MASK_PRECISE);
  safety.edge_distance_px =
      distance.at<float>(local.y + 1, local.x + 1);
  safety.edge_distance_short_side_ratio =
      safety.edge_distance_px / short_side;
  return safety;
}

bool WriteImagePath(const std::filesystem::path& path,
                    const cv::Mat& image,
                    SaveResult* save_result,
                    std::string* error) {
  if (image.empty()) {
    return true;
  }
  try {
    if (!cv::imwrite(path.string(), image)) {
      if (error != nullptr) {
        *error = "failed to write image: " + path.string();
      }
      return false;
    }
  } catch (const cv::Exception& exception) {
    if (error != nullptr) {
      *error = "failed to write image " + path.string() + ": " +
               exception.what();
    }
    return false;
  }
  if (save_result != nullptr) {
    save_result->files.push_back(path);
  }
  return true;
}

bool WriteImage(const std::filesystem::path& directory,
                const std::string& name,
                const cv::Mat& image,
                SaveResult* save_result,
                std::string* error) {
  return WriteImagePath(directory / (name + ".png"), image, save_result,
                        error);
}

}  // namespace

std::string BuildTimestampDirectoryName() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t time = std::chrono::system_clock::to_time_t(now);
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                      now.time_since_epoch())
                      .count() %
                  1000000000LL;

  std::tm local{};
  localtime_r(&time, &local);
  std::ostringstream out;
  out << std::put_time(&local, "%Y%m%d_%H%M%S") << "_"
      << std::setw(9) << std::setfill('0') << ns;
  return out.str();
}

bool SaveTopFaceDiagnostics(const std::filesystem::path& directory,
                            const VisionResult& result,
                            SaveResult* save_result,
                            std::string* error) {
  std::error_code ec;
  std::filesystem::create_directories(directory, ec);
  if (ec) {
    if (error != nullptr) {
      *error = "failed to create top-face report directory " +
               directory.string() + ": " + ec.message();
    }
    return false;
  }

  const std::filesystem::path target_directory =
      directory / "top_face_targets";
  std::filesystem::create_directories(target_directory, ec);
  if (ec) {
    if (error != nullptr) {
      *error = "failed to create top-face target directory " +
               target_directory.string() + ": " + ec.message();
    }
    return false;
  }

  if (save_result != nullptr) {
    save_result->directory = directory;
  }

  const std::filesystem::path csv_path =
      directory / "top_face_diagnostics.csv";
  std::ofstream csv(csv_path);
  if (!csv.is_open()) {
    if (error != nullptr) {
      *error = "failed to open top-face diagnostics CSV: " +
               csv_path.string();
    }
    return false;
  }

  csv << "index,color,attempted,success,failure_code,failure_detail,"
         "dominant_h,dominant_s,dominant_v,h_radius,s_min,s_max,v_min,v_max,"
         "candidate_pixels,eligible_pixels,peak_pixels,peak_ratio,"
         "final_mask_pixels,largest_component_pixels,second_component_pixels,"
         "largest_component_ratio,second_component_ratio,area_ratio,"
         "shape_ratio,center_shift_px,center_shift_short_side_ratio,"
         "coarse_yaw_deg,refined_yaw_deg,yaw_shift_deg,coarse_raw_status,"
         "coarse_status,coarse_updown,refined_raw_status,refined_status,"
         "refined_updown,coarse_center_x,coarse_center_y,refined_center_x,"
         "refined_center_y,refined_short_side_px,pick_x,pick_y,"
         "pick_edge_distance_px,pick_edge_distance_short_side_ratio\n";

  int index = 1;
  for (PieceColor color : ManagedPieceColors()) {
    const auto target_it = result.targets_by_color.find(color);
    if (target_it == result.targets_by_color.end()) {
      continue;
    }
    for (const Target& target : target_it->second) {
      const TopFaceRefinement& refinement = target.top_face;
      const PickSafety pick_safety = MeasurePickSafety(target);
      const double refined_short_side = std::min(
          refinement.refined_rect.size.width,
          refinement.refined_rect.size.height);
      csv << index << "," << PieceColorToString(color) << ","
          << BoolText(refinement.attempted) << ","
          << BoolText(refinement.success) << ","
          << CsvEscape(ToCString(refinement.failure_code)) << ","
          << CsvEscape(refinement.failure_detail) << ","
          << refinement.dominant_hsv[0] << ","
          << refinement.dominant_hsv[1] << ","
          << refinement.dominant_hsv[2] << "," << refinement.h_radius << ","
          << refinement.s_min << "," << refinement.s_max << ","
          << refinement.v_min << "," << refinement.v_max << ","
          << refinement.candidate_pixels << "," << refinement.eligible_pixels
          << "," << refinement.peak_pixels << "," << refinement.peak_ratio
          << "," << refinement.final_mask_pixels << ","
          << refinement.largest_component_pixels << ","
          << refinement.second_component_pixels << ","
          << refinement.largest_component_ratio << ","
          << refinement.second_component_ratio << "," << refinement.area_ratio
          << "," << refinement.shape_ratio << "," << refinement.center_shift_px
          << "," << refinement.center_shift_short_side_ratio << ","
          << RadToDeg(refinement.coarse_yaw_rad) << ","
          << RadToDeg(refinement.refined_yaw_rad) << ","
          << RadToDeg(refinement.yaw_shift_rad) << ","
          << refinement.coarse_raw_status_code << ","
          << refinement.coarse_status_code << ","
          << BoolText(refinement.coarse_updown) << ","
          << refinement.refined_raw_status_code << ","
          << refinement.refined_status_code << ","
          << BoolText(refinement.refined_updown) << ","
          << target.coarse_rect.center.x << ","
          << target.coarse_rect.center.y << ","
          << refinement.refined_rect.center.x << ","
          << refinement.refined_rect.center.y << ","
          << refined_short_side << "," << target.pick_point.x << ","
          << target.pick_point.y << "," << pick_safety.edge_distance_px
          << "," << pick_safety.edge_distance_short_side_ratio << "\n";

      ++index;
    }
  }

  csv.close();
  if (!csv) {
    if (error != nullptr) {
      *error = "failed to write top-face diagnostics CSV: " +
               csv_path.string();
    }
    return false;
  }
  if (save_result != nullptr) {
    save_result->files.push_back(csv_path);
  }

  index = 1;
  for (PieceColor color : ManagedPieceColors()) {
    const auto target_it = result.targets_by_color.find(color);
    if (target_it == result.targets_by_color.end()) {
      continue;
    }
    for (const Target& target : target_it->second) {
      const TopFaceRefinement& refinement = target.top_face;
      const std::string prefix = "target_" + Pad3(index) + "_" +
                                 PieceColorToString(color);
      if (!WriteImagePath(target_directory / (prefix + "_candidate.png"),
                          refinement.candidate_mask_roi, save_result, error) ||
          !WriteImagePath(target_directory / (prefix + "_hsv.png"),
                          refinement.hsv_mask_roi, save_result, error) ||
          !WriteImagePath(target_directory / (prefix + "_refined.png"),
                          refinement.refined_mask_roi, save_result, error)) {
        return false;
      }
      ++index;
    }
  }
  return true;
}

bool SaveImages(const std::filesystem::path& output_root,
                const VisionResult& result,
                const cv::Mat& fallback_raw,
                bool save_raw,
                const std::string& directory_name,
                SaveResult* save_result,
                std::string* error) {
  const std::string final_directory_name =
      directory_name.empty() ? BuildTimestampDirectoryName() : directory_name;
  const std::filesystem::path directory = output_root / final_directory_name;

  std::error_code ec;
  std::filesystem::create_directories(directory, ec);
  if (ec) {
    if (error != nullptr) {
      *error = "failed to create vision report directory: " + ec.message();
    }
    return false;
  }

  SaveResult local_result;
  local_result.directory = directory;

  const auto write = [&](const std::string& name, const cv::Mat& image) {
    return WriteImage(directory, name, image, &local_result, error);
  };

  if (save_raw &&
      !write("00_raw", result.raw_image.empty() ? fallback_raw : result.raw_image)) {
    return false;
  }
  if (!write("01_working", result.working_image) ||
      !write("02_preprocessed_kmeans", result.preprocessed_image) ||
      !write("03_gray", result.gray_image) ||
      !write("04_otsu_binary", result.otsu_mask) ||
      !write("05_inverted", result.inverted_mask) ||
      !write("06_final_mask", result.binary_mask) ||
      !write("07_topface", result.top_face_mask) ||
      !write("08_annotated", result.annotated)) {
    return false;
  }

  if (!SaveTopFaceDiagnostics(directory, result, &local_result, error)) {
    return false;
  }

  if (save_result != nullptr) {
    *save_result = local_result;
  }
  return true;
}

}  // namespace vision_report_io
}  // namespace letbe
