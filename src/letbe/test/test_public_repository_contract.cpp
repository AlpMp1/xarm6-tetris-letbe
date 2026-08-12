#include <fstream>
#include <iterator>
#include <stdexcept>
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

double ParseNumericScalar(const std::string& text, const std::string& key) {
  const std::size_t key_position = text.find(key);
  if (key_position == std::string::npos) {
    throw std::runtime_error("missing numeric config key: " + key);
  }
  const std::size_t value_position = key_position + key.size();
  return std::stod(text.substr(value_position));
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
  EXPECT_NE(config.find("transfer_motion:\n  enabled: false"),
            std::string::npos);
  EXPECT_NE(config.find("preparation_ik_attempts: 3"), std::string::npos);
  EXPECT_DOUBLE_EQ(ParseNumericScalar(config, "joint_speed_deg_s:"), 80.0);
  EXPECT_DOUBLE_EQ(ParseNumericScalar(config, "blend_radius_mm:"), 10.0);
  EXPECT_DOUBLE_EQ(ParseNumericScalar(config, "max_j6_jump_deg:"), 180.0);
  EXPECT_NE(config.find("pipelined_execution_enabled: true"),
            std::string::npos);
  EXPECT_EQ(Count(config, "stable_green_enabled:"), 1U);
}

TEST(PublicRepositoryContract, DoesNotDependOnDeveloperWorkspacePath) {
  const std::string config = ReadFile(LETBE_APP_CONFIG_PATH);
  const std::string ui = ReadFile(LETBE_CALIBRATION_UI_SOURCE_PATH);
  const std::string planner = ReadFile(LETBE_PLANNER_SOURCE_PATH);
  const std::string move_service = ReadFile(LETBE_MOVE_SERVICE_SOURCE_PATH);

  EXPECT_EQ(config.find("/home/"), std::string::npos);
  EXPECT_EQ(ui.find("/home/"), std::string::npos);
  EXPECT_EQ(planner.find("/home/"), std::string::npos);
  EXPECT_EQ(move_service.find("/home/"), std::string::npos);
}

TEST(PublicRepositoryContract, FullRunUsesBoundedTransferAndRuntimeFallback) {
  const std::string planner = ReadFile(LETBE_PLANNER_SOURCE_PATH);
  const std::string move_service = ReadFile(LETBE_MOVE_SERVICE_SOURCE_PATH);

  EXPECT_NE(planner.find("SelectExecutionRoute("), std::string::npos);
  EXPECT_NE(planner.find("PrepareTransferCommands("), std::string::npos);
  EXPECT_EQ(planner.find("PreflightRun("), std::string::npos);
  EXPECT_EQ(planner.find("BuildControllerMotionPlan("), std::string::npos);
  EXPECT_NE(move_service.find("SelectLiveJointCandidate("),
            std::string::npos);
  EXPECT_NE(move_service.find(
                "JointTransferRequested(config_.transfer_motion.enabled"),
            std::string::npos);
  EXPECT_NE(move_service.find("service.request.data = 4"),
            std::string::npos);
  EXPECT_NE(move_service.find("CheckJointPath("), std::string::npos);
  EXPECT_NE(move_service.find("{before.joints, target}"),
            std::string::npos);
  EXPECT_NE(move_service.find("MoveCartesianToCartesianBlend("),
            std::string::npos);
  EXPECT_NE(move_service.find("move_jointb"), std::string::npos);
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
