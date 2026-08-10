#include <fstream>
#include <iterator>
#include <string>

#include <gtest/gtest.h>

namespace letbe {
namespace {

std::string ReadFile(const std::string& path) {
  std::ifstream input(path);
  return std::string(std::istreambuf_iterator<char>(input),
                     std::istreambuf_iterator<char>());
}

std::size_t Count(const std::string& text, const std::string& needle) {
  std::size_t count = 0;
  std::size_t position = 0;
  while ((position = text.find(needle, position)) != std::string::npos) {
    ++count;
    position += needle.size();
  }
  return count;
}

TEST(PublicRepositoryContract, DeclaresMitLicenseAndPublicMaintainer) {
  const std::string license = ReadFile(LETBE_LICENSE_PATH);
  const std::string package = ReadFile(LETBE_PACKAGE_XML_PATH);

  EXPECT_NE(license.find("MIT License"), std::string::npos);
  EXPECT_NE(license.find("Copyright (c) 2026 AlpMp1"), std::string::npos);
  EXPECT_NE(package.find("AlpMp1@users.noreply.github.com"),
            std::string::npos);
  EXPECT_NE(package.find("<license>MIT</license>"), std::string::npos);
}

TEST(PublicRepositoryContract, ShipsWithSafeRuntimeDefaults) {
  const std::string config = ReadFile(LETBE_APP_CONFIG_PATH);

  EXPECT_NE(config.find("ip_address: \"\""), std::string::npos);
  EXPECT_NE(config.find("dry_run: true"), std::string::npos);
  EXPECT_NE(config.find("safety_enabled: true"), std::string::npos);
  EXPECT_NE(config.find("transfer_motion:\n  enabled: false"),
            std::string::npos);
  EXPECT_NE(config.find("preflight_enabled: true"), std::string::npos);
  EXPECT_EQ(Count(config, "stable_green_enabled:"), 1U);
}

TEST(PublicRepositoryContract, DoesNotDependOnDeveloperWorkspacePath) {
  const std::string config = ReadFile(LETBE_APP_CONFIG_PATH);
  const std::string ui = ReadFile(LETBE_CALIBRATION_UI_SOURCE_PATH);
  const std::string report = ReadFile(LETBE_SPEED_REPORT_SOURCE_PATH);

  EXPECT_EQ(config.find("/home/lhy/xarm_ws"), std::string::npos);
  EXPECT_EQ(ui.find("/home/lhy/xarm_ws"), std::string::npos);
  EXPECT_EQ(report.find("/home/lhy/xarm_ws"), std::string::npos);
}

TEST(PublicRepositoryContract, FullRunUsesExactMixedControllerCheck) {
  const std::string planner = ReadFile(LETBE_PLANNER_SOURCE_PATH);
  const std::size_t begin =
      planner.find("PathCheckResult CheckMotionCandidatePath(");
  ASSERT_NE(begin, std::string::npos);
  const std::size_t end = planner.find("\n  bool ", begin + 1);
  ASSERT_NE(end, std::string::npos);
  const std::string function = planner.substr(begin, end - begin);

  EXPECT_NE(std::string::npos, function.find("CheckMotionPath"));
  EXPECT_EQ(std::string::npos, function.find("CheckJointPath"));
  EXPECT_EQ(std::string::npos, function.find("CheckCartesianPath"));
  EXPECT_NE(std::string::npos,
            planner.find("BuildControllerMotionPlan("));
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
