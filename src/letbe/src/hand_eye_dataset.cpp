#include "letbe/hand_eye_dataset.h"

#include <fstream>
#include <sstream>

#include <orbbec_camera/json.hpp>

namespace letbe {
namespace robotics_calibration {
namespace {

using nlohmann::json;

json PoseToJson(const Pose& pose) {
  json matrix = json::array();
  const cv::Mat r = RotationPart(pose);
  const cv::Mat t = TranslationPart(pose);
  const std::array<double, 3> rpy = RpyFromRotation(r);

  json row_major = json::array();
  for (int row = 0; row < 4; ++row) {
    json line = json::array();
    for (int col = 0; col < 4; ++col) {
      line.push_back(pose.at<double>(row, col));
    }
    row_major.push_back(line);
  }

  json out;
  out["translation_mm"] = {t.at<double>(0), t.at<double>(1), t.at<double>(2)};
  out["rpy_rad"] = {rpy[0], rpy[1], rpy[2]};
  out["matrix_4x4"] = row_major;
  return out;
}

Pose PoseFromJson(const json& value) {
  Pose pose = MakeIdentityPose();
  if (!value.is_object()) {
    return pose;
  }
  if (value.contains("matrix_4x4") && value["matrix_4x4"].is_array() &&
      value["matrix_4x4"].size() == 4) {
    int row = 0;
    for (const json& line : value["matrix_4x4"]) {
      if (!line.is_array() || line.size() != 4) {
        continue;
      }
      int col = 0;
      for (const json& entry : line) {
        if (entry.is_number() && row < 4 && col < 4) {
          pose.at<double>(row, col) = entry.get<double>();
        }
        ++col;
      }
      ++row;
    }
  }
  return pose;
}

json IntrinsicsToJson(const CameraIntrinsics& intrinsics) {
  json out;
  out["fx"] = intrinsics.K.at<double>(0, 0);
  out["fy"] = intrinsics.K.at<double>(1, 1);
  out["cx"] = intrinsics.K.at<double>(0, 2);
  out["cy"] = intrinsics.K.at<double>(1, 2);
  out["matrix_3x3"] = json::array();
  for (int row = 0; row < 3; ++row) {
    json line = json::array();
    for (int col = 0; col < 3; ++col) {
      line.push_back(intrinsics.K.at<double>(row, col));
    }
    out["matrix_3x3"].push_back(line);
  }
  return out;
}

CameraIntrinsics IntrinsicsFromJson(const json& value) {
  CameraIntrinsics intrinsics;
  if (!value.is_object()) {
    return intrinsics;
  }
  if (value.contains("matrix_3x3") && value["matrix_3x3"].is_array() &&
      value["matrix_3x3"].size() == 3) {
    int row = 0;
    for (const json& line : value["matrix_3x3"]) {
      if (!line.is_array() || line.size() != 3) {
        continue;
      }
      int col = 0;
      for (const json& entry : line) {
        if (entry.is_number() && row < 3 && col < 3) {
          intrinsics.K.at<double>(row, col) = entry.get<double>();
        }
        ++col;
      }
      ++row;
    }
  }
  return intrinsics;
}

json SampleToJson(const HandEyeSample& sample) {
  json out;
  out["sample_id"] = sample.sample_id;
  out["timestamp"] = sample.timestamp_sec;
  out["image_path"] = sample.image_path;
  out["debug_image_path"] = sample.debug_image_path;
  out["camera_info"] = IntrinsicsToJson(sample.camera_info);
  out["robot_base_T_flange"] = PoseToJson(sample.base_T_flange);
  out["camera_T_grid"] = PoseToJson(sample.camera_T_grid);
  out["detected_points"] = sample.detected_points;
  out["reprojection_error_px"] = sample.reprojection_error_px;
  return out;
}

HandEyeSample SampleFromJson(const json& value) {
  HandEyeSample sample;
  sample.sample_id = value.value("sample_id", 0);
  sample.timestamp_sec = value.value("timestamp", 0.0);
  sample.image_path = value.value("image_path", std::string());
  sample.debug_image_path =
      value.value("debug_image_path", std::string());
  if (value.contains("camera_info")) {
    sample.camera_info = IntrinsicsFromJson(value["camera_info"]);
  }
  if (value.contains("robot_base_T_flange")) {
    sample.base_T_flange = PoseFromJson(value["robot_base_T_flange"]);
  }
  if (value.contains("camera_T_grid")) {
    sample.camera_T_grid = PoseFromJson(value["camera_T_grid"]);
  }
  sample.detected_points = value.value("detected_points", 0);
  sample.reprojection_error_px = value.value("reprojection_error_px", 0.0);
  return sample;
}

}  // namespace

int AppendSample(HandEyeDataset* dataset, const HandEyeSample& sample) {
  if (dataset == nullptr) {
    return 0;
  }
  dataset->samples.push_back(sample);
  dataset->samples.back().sample_id =
      static_cast<int>(dataset->samples.size());
  return dataset->samples.back().sample_id;
}

bool SaveHandEyeDataset(const std::string& path,
                        const HandEyeDataset& dataset,
                        std::string* error) {
  json root;
  root["samples"] = json::array();
  for (const HandEyeSample& sample : dataset.samples) {
    root["samples"].push_back(SampleToJson(sample));
  }
  std::ofstream output(path);
  if (!output.is_open()) {
    if (error != nullptr) {
      *error = "cannot open dataset for writing: " + path;
    }
    return false;
  }
  output << root.dump(2) << "\n";
  return true;
}

bool LoadHandEyeDataset(const std::string& path,
                        HandEyeDataset* dataset,
                        std::string* error) {
  if (dataset == nullptr) {
    if (error != nullptr) {
      *error = "dataset pointer is null";
    }
    return false;
  }
  std::ifstream input(path);
  if (!input.is_open()) {
    if (error != nullptr) {
      *error = "cannot open dataset: " + path;
    }
    return false;
  }
  json root;
  try {
    input >> root;
  } catch (const std::exception& e) {
    if (error != nullptr) {
      *error = std::string("invalid dataset JSON: ") + e.what();
    }
    return false;
  }
  dataset->samples.clear();
  if (!root.contains("samples") || !root["samples"].is_array()) {
    if (error != nullptr) {
      *error = "dataset JSON missing samples array";
    }
    return false;
  }
  for (const json& value : root["samples"]) {
    dataset->samples.push_back(SampleFromJson(value));
  }
  return true;
}

}  // namespace robotics_calibration
}  // namespace letbe
