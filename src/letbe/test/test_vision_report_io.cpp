#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include <gtest/gtest.h>
#include <opencv2/core.hpp>

#include "letbe/types.h"
#include "letbe/vision_report_io.h"

namespace letbe {
namespace {

std::string ReadFile(const std::filesystem::path& path) {
  std::ifstream input(path);
  std::ostringstream contents;
  contents << input.rdbuf();
  return contents.str();
}

bool ContainsSavedPath(const vision_report_io::SaveResult& save_result,
                       const std::filesystem::path& path) {
  return std::find(save_result.files.begin(), save_result.files.end(), path) !=
         save_result.files.end();
}

TEST(VisionReportIoTest, SavesReportImagesIntoDedicatedDirectory) {
  const std::filesystem::path root =
      std::filesystem::temp_directory_path() / "letbe_vision_report_io_test";
  std::filesystem::remove_all(root);

  VisionResult result;
  result.raw_image = cv::Mat(8, 8, CV_8UC3, cv::Scalar(10, 20, 30));
  result.binary_mask = cv::Mat(8, 8, CV_8UC1, cv::Scalar(255));
  result.annotated = cv::Mat(8, 8, CV_8UC3, cv::Scalar(30, 20, 10));

  Target green;
  green.color = PieceColor::GREEN;
  green.top_face.attempted = true;
  green.top_face.success = true;
  green.top_face.failure_code = TopFaceFailureCode::kNone;
  green.top_face.dominant_hsv = cv::Vec3d(61.0, 142.0, 213.0);
  green.top_face.area_ratio = 0.82;
  green.top_face.center_shift_px = 1.5;
  green.top_face.yaw_shift_rad = 0.1;
  green.coarse_rect = cv::RotatedRect(cv::Point2f(14.0f, 14.0f),
                                      cv::Size2f(10.0f, 8.0f), 0.0f);
  green.top_face.roi = cv::Rect(10, 10, 8, 8);
  green.top_face.refined_rect = cv::RotatedRect(
      cv::Point2f(14.0f, 14.0f), cv::Size2f(6.0f, 6.0f), 0.0f);
  green.pick_point = cv::Point2d(14.0, 14.0);
  green.top_face.candidate_mask_roi =
      cv::Mat(8, 8, CV_8UC1, cv::Scalar(255));
  green.top_face.hsv_mask_roi = cv::Mat(8, 8, CV_8UC1, cv::Scalar(128));
  green.top_face.refined_mask_roi =
      cv::Mat(8, 8, CV_8UC1, cv::Scalar(255));
  result.targets_by_color[PieceColor::GREEN].push_back(green);

  Target blue;
  blue.color = PieceColor::BLUE;
  blue.top_face.attempted = true;
  blue.top_face.success = false;
  blue.top_face.failure_code = TopFaceFailureCode::kCodeMismatch;
  blue.top_face.failure_detail = "decoded, \"wrong\"\nvalue";
  result.targets_by_color[PieceColor::BLUE].push_back(blue);

  vision_report_io::SaveResult save_result;
  std::string error;
  ASSERT_TRUE(vision_report_io::SaveImages(
      root, result, cv::Mat(), true, "20260707_153000_123456789",
      &save_result, &error))
      << error;

  EXPECT_EQ(root / "20260707_153000_123456789", save_result.directory);
  EXPECT_TRUE(std::filesystem::exists(save_result.directory / "00_raw.png"));
  EXPECT_TRUE(std::filesystem::exists(save_result.directory / "06_final_mask.png"));
  EXPECT_TRUE(std::filesystem::exists(save_result.directory / "08_annotated.png"));
  EXPECT_FALSE(std::filesystem::exists(root / "20260707_153000_123456789_00_raw.png"));

  const std::filesystem::path diagnostics_csv =
      save_result.directory / "top_face_diagnostics.csv";
  const std::filesystem::path candidate_mask =
      save_result.directory /
      "top_face_targets/target_001_GREEN_candidate.png";
  const std::filesystem::path hsv_mask =
      save_result.directory / "top_face_targets/target_001_GREEN_hsv.png";
  const std::filesystem::path refined_mask =
      save_result.directory /
      "top_face_targets/target_001_GREEN_refined.png";
  EXPECT_TRUE(std::filesystem::exists(diagnostics_csv));
  EXPECT_TRUE(std::filesystem::exists(candidate_mask));
  EXPECT_TRUE(std::filesystem::exists(hsv_mask));
  EXPECT_TRUE(std::filesystem::exists(refined_mask));
  EXPECT_FALSE(std::filesystem::exists(
      save_result.directory /
      "top_face_targets/target_002_BLUE_candidate.png"));

  const std::string csv = ReadFile(diagnostics_csv);
  const std::string expected_header =
      "index,color,attempted,success,failure_code,failure_detail,dominant_h,"
      "dominant_s,dominant_v,h_radius,s_min,s_max,v_min,v_max,"
      "candidate_pixels,eligible_pixels,peak_pixels,peak_ratio,"
      "final_mask_pixels,largest_component_pixels,second_component_pixels,"
      "largest_component_ratio,second_component_ratio,area_ratio,shape_ratio,"
      "center_shift_px,center_shift_short_side_ratio,coarse_yaw_deg,"
      "refined_yaw_deg,yaw_shift_deg,coarse_raw_status,coarse_status,"
      "coarse_updown,refined_raw_status,refined_status,refined_updown,"
      "coarse_center_x,coarse_center_y,refined_center_x,refined_center_y,"
      "refined_short_side_px,pick_x,pick_y,pick_edge_distance_px,"
      "pick_edge_distance_short_side_ratio\n";
  EXPECT_EQ(0U, csv.find(expected_header));
  EXPECT_NE(std::string::npos, csv.find("dominant_h,dominant_s,dominant_v"));
  EXPECT_NE(std::string::npos, csv.find("area_ratio"));
  EXPECT_NE(std::string::npos, csv.find("center_shift_px"));
  EXPECT_NE(std::string::npos, csv.find("yaw_shift_deg"));
  EXPECT_NE(std::string::npos, csv.find("failure_code"));
  EXPECT_NE(std::string::npos, csv.find("CODE_MISMATCH"));
  EXPECT_NE(std::string::npos, csv.find("\n1,GREEN,true,true,NONE,"));
  EXPECT_NE(std::string::npos,
            csv.find(",14,14,14,14,6,14,14,4,0.666667\n"));
  EXPECT_NE(std::string::npos,
            csv.find("\n2,BLUE,true,false,CODE_MISMATCH,"));
  EXPECT_NE(std::string::npos,
            csv.find("\"decoded, \"\"wrong\"\"\nvalue\""));

  EXPECT_TRUE(ContainsSavedPath(save_result, diagnostics_csv));
  EXPECT_TRUE(ContainsSavedPath(save_result, candidate_mask));
  EXPECT_TRUE(ContainsSavedPath(save_result, hsv_mask));
  EXPECT_TRUE(ContainsSavedPath(save_result, refined_mask));
  EXPECT_EQ(7U, save_result.files.size());

  std::filesystem::remove_all(root);
}

TEST(VisionReportIoTest, RecordsZeroPickSafetyWhenPickIsOutsideRefinedMask) {
  const std::filesystem::path directory =
      std::filesystem::temp_directory_path() /
      "letbe_vision_report_io_pick_outside";
  std::filesystem::remove_all(directory);

  VisionResult result;
  Target green;
  green.color = PieceColor::GREEN;
  green.top_face.roi = cv::Rect(10, 10, 8, 8);
  green.top_face.refined_rect = cv::RotatedRect(
      cv::Point2f(14.0f, 14.0f), cv::Size2f(6.0f, 6.0f), 0.0f);
  green.top_face.refined_mask_roi =
      cv::Mat(8, 8, CV_8UC1, cv::Scalar(255));
  green.pick_point = cv::Point2d(100.0, 100.0);
  result.targets_by_color[PieceColor::GREEN].push_back(green);

  vision_report_io::SaveResult save_result;
  std::string error;
  ASSERT_TRUE(vision_report_io::SaveTopFaceDiagnostics(
      directory, result, &save_result, &error))
      << error;

  const std::string csv =
      ReadFile(directory / "top_face_diagnostics.csv");
  EXPECT_NE(std::string::npos,
            csv.find(",14,14,6,100,100,0,0\n"));

  std::filesystem::remove_all(directory);
}

TEST(VisionReportIoTest, RejectsNonDirectoryOutputWithUsefulError) {
  const std::filesystem::path path =
      std::filesystem::temp_directory_path() /
      "letbe_vision_report_io_not_a_directory";
  std::filesystem::remove_all(path);
  {
    std::ofstream output(path);
    output << "occupied";
  }

  vision_report_io::SaveResult save_result;
  std::string error;
  EXPECT_FALSE(vision_report_io::SaveTopFaceDiagnostics(
      path, VisionResult(), &save_result, &error));
  EXPECT_FALSE(error.empty());
  EXPECT_TRUE(save_result.files.empty());

  std::filesystem::remove(path);
}

TEST(VisionReportIoTest, RecordsCompletedCsvWhenMaskWriteFails) {
  const std::filesystem::path directory =
      std::filesystem::temp_directory_path() /
      "letbe_vision_report_io_mask_write_failure";
  std::filesystem::remove_all(directory);
  const std::filesystem::path blocked_mask =
      directory / "top_face_targets/target_001_GREEN_candidate.png";
  std::filesystem::create_directories(blocked_mask);

  VisionResult result;
  Target green;
  green.color = PieceColor::GREEN;
  green.top_face.candidate_mask_roi =
      cv::Mat(8, 8, CV_8UC1, cv::Scalar(255));
  result.targets_by_color[PieceColor::GREEN].push_back(green);

  vision_report_io::SaveResult save_result;
  std::string error;
  EXPECT_FALSE(vision_report_io::SaveTopFaceDiagnostics(
      directory, result, &save_result, &error));
  EXPECT_FALSE(error.empty());
  const std::filesystem::path csv_path =
      directory / "top_face_diagnostics.csv";
  EXPECT_TRUE(std::filesystem::exists(csv_path));
  EXPECT_TRUE(ContainsSavedPath(save_result, csv_path));
  EXPECT_FALSE(ContainsSavedPath(save_result, blocked_mask));

  std::filesystem::remove_all(directory);
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
