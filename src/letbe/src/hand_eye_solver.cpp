#include "letbe/hand_eye_solver.h"

#include <cmath>
#include <random>

namespace letbe {
namespace robotics_calibration {
namespace {

void DecomposePose(const Pose& pose, std::vector<cv::Mat>* rotations,
                   std::vector<cv::Mat>* translations) {
  rotations->push_back(RotationPart(pose));
  translations->push_back(TranslationPart(pose));
}

}  // namespace

HandEyeResult SolveHandEye(const std::vector<Pose>& base_T_flange,
                           const std::vector<Pose>& camera_T_grid,
                           cv::HandEyeCalibrationMethod method) {
  HandEyeResult result;
  result.method = static_cast<int>(method);
  result.sample_count = static_cast<int>(base_T_flange.size());
  if (base_T_flange.size() != camera_T_grid.size() ||
      base_T_flange.size() < 2) {
    result.status = "SAMPLE_COUNT";
    return result;
  }

  std::vector<cv::Mat> gripper2base_R;
  std::vector<cv::Mat> gripper2base_t;
  std::vector<cv::Mat> target2cam_R;
  std::vector<cv::Mat> target2cam_t;
  for (size_t i = 0; i < base_T_flange.size(); ++i) {
    DecomposePose(base_T_flange[i], &gripper2base_R, &gripper2base_t);
    DecomposePose(camera_T_grid[i], &target2cam_R, &target2cam_t);
  }

  // Solve with the requested method.
  cv::Mat R_cam2gripper;
  cv::Mat t_cam2gripper;
  try {
    cv::calibrateHandEye(gripper2base_R, gripper2base_t, target2cam_R,
                         target2cam_t, R_cam2gripper, t_cam2gripper, method);
  } catch (const cv::Exception& e) {
    result.status = std::string("CALIBRATE_HAND_EYE_FAILED: ") + e.what();
    return result;
  }
  result.flange_T_camera =
      PoseFromRotationTranslation(R_cam2gripper, t_cam2gripper);
  result.ok = true;
  result.status = "OK";

  // Also solve with every available method for comparison.
  const cv::HandEyeCalibrationMethod methods[] = {
      cv::CALIB_HAND_EYE_TSAI,      cv::CALIB_HAND_EYE_PARK,
      cv::CALIB_HAND_EYE_HORAUD,    cv::CALIB_HAND_EYE_DANIILIDIS,
      cv::CALIB_HAND_EYE_ANDREFF};
  for (cv::HandEyeCalibrationMethod m : methods) {
    cv::Mat Rm;
    cv::Mat tm;
    try {
      cv::calibrateHandEye(gripper2base_R, gripper2base_t, target2cam_R,
                           target2cam_t, Rm, tm, m);
      HandEyeResult variant;
      variant.ok = true;
      variant.method = static_cast<int>(m);
      variant.sample_count = result.sample_count;
      variant.flange_T_camera = PoseFromRotationTranslation(Rm, tm);
      variant.status = "OK";
      result.all_methods.push_back(std::move(variant));
    } catch (const cv::Exception&) {
      // Skip methods that fail on this dataset.
    }
  }
  return result;
}

SyntheticHandEyeData GenerateSyntheticHandEyeData(int sample_count,
                                                  double translation_scale_mm) {
  SyntheticHandEyeData data;
  data.flange_T_camera = PoseFromRotationTranslation(
      RotationFromRpy(0.2, -0.35, 0.15),
      (cv::Mat_<double>(3, 1) << 30.0, -20.0, 55.0));
  data.base_T_grid = PoseFromRotationTranslation(
      RotationFromRpy(-0.1, 0.05, 0.0),
      (cv::Mat_<double>(3, 1) << 200.0, 100.0, translation_scale_mm));

  std::mt19937 rng(12345);
  std::uniform_real_distribution<double> angle(-0.4, 0.4);
  std::uniform_real_distribution<double> offset(-60.0, 60.0);

  for (int i = 0; i < sample_count; ++i) {
    const Pose base_T_flange = PoseFromRotationTranslation(
        RotationFromRpy(angle(rng), angle(rng), angle(rng)),
        (cv::Mat_<double>(3, 1) << 300.0 + offset(rng),
         200.0 + offset(rng), 400.0 + offset(rng)));
    data.base_T_flange.push_back(base_T_flange);

    // C_T_G = inv(B_T_F * F_T_C) * B_T_G
    //        = inv(B_T_C) * B_T_G
    const Pose base_T_camera =
        ComposePose(base_T_flange, data.flange_T_camera);
    const Pose camera_T_base = InvertPose(base_T_camera);
    const Pose camera_T_grid = ComposePose(camera_T_base, data.base_T_grid);
    data.camera_T_grid.push_back(camera_T_grid);
  }
  return data;
}

}  // namespace robotics_calibration
}  // namespace letbe
