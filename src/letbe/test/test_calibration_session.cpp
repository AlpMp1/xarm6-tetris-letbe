#include <gtest/gtest.h>

#include <array>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "letbe/calibration_session.h"

namespace {

namespace fs = std::filesystem;
using letbe::calibration::CalibrationArea;
using letbe::calibration::CreateSession;
using letbe::calibration::InitPlaceTemplate;
using letbe::calibration::LoadSessionRows;
using letbe::calibration::SessionPaths;
using letbe::calibration::SessionRow;
using letbe::calibration::UpsertRobotPose;
using letbe::calibration::UpsertSourcePoint;

fs::path TestRoot(const std::string& name) {
  fs::path root = fs::temp_directory_path() / ("letbe_" + name);
  fs::remove_all(root);
  fs::create_directories(root);
  return root;
}

std::string Slurp(const fs::path& path) {
  std::ifstream input(path);
  return std::string(std::istreambuf_iterator<char>(input),
                     std::istreambuf_iterator<char>());
}

TEST(CalibrationSessionTest, CreatesIndependentPickAndPlaceDirectories) {
  const fs::path root = TestRoot("session_dirs");
  std::string error;

  const std::optional<SessionPaths> pick =
      CreateSession(root, CalibrationArea::kPick, "20260706_120000", &error);
  ASSERT_TRUE(pick.has_value()) << error;
  const std::optional<SessionPaths> place =
      CreateSession(root, CalibrationArea::kPlace, "20260706_120001", &error);
  ASSERT_TRUE(place.has_value()) << error;

  EXPECT_NE(pick->root, place->root);
  EXPECT_EQ(pick->root.filename().string(), "pick_session_20260706_120000");
  EXPECT_EQ(place->root.filename().string(), "place_session_20260706_120001");
  EXPECT_TRUE(fs::is_directory(pick->frames));
  EXPECT_TRUE(fs::exists(pick->pairs_csv));
  EXPECT_TRUE(fs::exists(place->pairs_csv));
  EXPECT_TRUE(fs::exists(pick->operation_log));
  EXPECT_TRUE(fs::exists(place->operation_log));
}

TEST(CalibrationSessionTest, OverwritesPixelButKeepsRobotPoseAndMarksReview) {
  const fs::path root = TestRoot("session_overwrite_pixel");
  std::string error;
  const std::optional<SessionPaths> session =
      CreateSession(root, CalibrationArea::kPick, "20260706_120002", &error);
  ASSERT_TRUE(session.has_value()) << error;

  bool pose_needs_review = false;
  ASSERT_TRUE(UpsertSourcePoint(*session, "p01", 100.0, 200.0,
                                &pose_needs_review, &error))
      << error;
  EXPECT_FALSE(pose_needs_review);

  ASSERT_TRUE(UpsertRobotPose(*session, "p01",
                              {300.0, -50.0, 90.0, 3.14, 0.0, 0.1}, &error))
      << error;

  ASSERT_TRUE(UpsertSourcePoint(*session, "p01", 101.5, 202.5,
                                &pose_needs_review, &error))
      << error;
  EXPECT_TRUE(pose_needs_review);

  std::vector<SessionRow> rows;
  ASSERT_TRUE(LoadSessionRows(*session, &rows, &error)) << error;
  ASSERT_EQ(rows.size(), 1u);
  EXPECT_DOUBLE_EQ(*rows[0].source_x, 101.5);
  EXPECT_DOUBLE_EQ(*rows[0].source_y, 202.5);
  EXPECT_DOUBLE_EQ(*rows[0].robot_x, 300.0);
  EXPECT_TRUE(rows[0].pose_needs_review);
}

TEST(CalibrationSessionTest, WritesCurrentPoseByLabel) {
  const fs::path root = TestRoot("session_pose");
  std::string error;
  const std::optional<SessionPaths> session =
      CreateSession(root, CalibrationArea::kPlace, "20260706_120003", &error);
  ASSERT_TRUE(session.has_value()) << error;

  ASSERT_TRUE(UpsertRobotPose(*session, "p07",
                              {10.0, 20.0, 30.0, 1.0, 2.0, 3.0}, &error))
      << error;

  std::vector<SessionRow> rows;
  ASSERT_TRUE(LoadSessionRows(*session, &rows, &error)) << error;
  ASSERT_EQ(rows.size(), 1u);
  EXPECT_EQ(rows[0].label, "p07");
  EXPECT_DOUBLE_EQ(*rows[0].robot_x, 10.0);
  EXPECT_DOUBLE_EQ(*rows[0].robot_y, 20.0);
  EXPECT_DOUBLE_EQ(*rows[0].robot_z, 30.0);
  EXPECT_DOUBLE_EQ(*rows[0].robot_roll, 1.0);
  EXPECT_DOUBLE_EQ(*rows[0].robot_pitch, 2.0);
  EXPECT_DOUBLE_EQ(*rows[0].robot_yaw, 3.0);
}

TEST(CalibrationSessionTest, InitializesPlaceTemplateWithNineRows) {
  const fs::path root = TestRoot("session_place_template");
  std::string error;
  const std::optional<SessionPaths> session =
      CreateSession(root, CalibrationArea::kPlace, "20260706_120004", &error);
  ASSERT_TRUE(session.has_value()) << error;

  ASSERT_TRUE(InitPlaceTemplate(*session, &error)) << error;

  std::vector<SessionRow> rows;
  ASSERT_TRUE(LoadSessionRows(*session, &rows, &error)) << error;
  ASSERT_EQ(rows.size(), 9u);
  EXPECT_EQ(rows[0].label, "p01");
  EXPECT_DOUBLE_EQ(*rows[0].source_x, 0.0);
  EXPECT_DOUBLE_EQ(*rows[0].source_y, 0.0);
  EXPECT_EQ(rows[8].label, "p09");
  EXPECT_DOUBLE_EQ(*rows[8].source_x, 13.0);
  EXPECT_DOUBLE_EQ(*rows[8].source_y, 9.0);

  const std::string csv = Slurp(session->pairs_csv);
  EXPECT_NE(csv.find("p05,7.000000,4.000000"), std::string::npos);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
