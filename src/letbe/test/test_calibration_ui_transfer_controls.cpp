#include <gtest/gtest.h>

#include <fstream>
#include <iterator>
#include <string>

namespace {

std::string ReadFile(const std::string& path) {
  std::ifstream input(path);
  return std::string(std::istreambuf_iterator<char>(input),
                     std::istreambuf_iterator<char>());
}

void ExpectContains(const std::string& source, const std::string& token) {
  EXPECT_NE(source.find(token), std::string::npos) << token;
}

TEST(CalibrationUiTransferControlsTest, ExposesOneSwitchAndSevenParameters) {
  const std::string source = ReadFile(LETBE_UI_NODE_SOURCE_PATH);
  for (const std::string& path : {
           "transfer_motion/enabled",
           "transfer_motion/preparation_ik_attempts",
           "transfer_motion/joint_speed_deg_s",
           "transfer_motion/joint_acc_deg_s2",
           "transfer_motion/blend_radius_mm",
           "transfer_motion/timeout_sec",
           "transfer_motion/max_other_joint_jump_deg",
           "transfer_motion/max_j6_jump_deg"}) {
    ExpectContains(source, path);
  }
  EXPECT_EQ(source.find("transfer_motion/joint_tolerance_deg"),
            std::string::npos);
  EXPECT_EQ(source.find("j6_control/"), std::string::npos);
}

TEST(CalibrationUiTransferControlsTest, ExplainsImmediateAndAuthorizedRoutes) {
  const std::string html = ReadFile(LETBE_RUN_HTML_PATH);
  const std::string script = ReadFile(LETBE_RUN_JS_PATH);
  ExpectContains(html, "高位关节转运状态");
  ExpectContains(html, "id=\"authorizeExecution\"");
  ExpectContains(script, "Enter 后直接执行");
  ExpectContains(script, "awaiting_execution");
  ExpectContains(script, "等待高位转运准备");
}

TEST(CalibrationUiTransferControlsTest, RemovesUnwindAndSoftwareLimitUi) {
  const std::string html = ReadFile(LETBE_RUN_HTML_PATH);
  const std::string script = ReadFile(LETBE_RUN_JS_PATH);
  EXPECT_EQ(html.find("解缠"), std::string::npos);
  EXPECT_EQ(html.find("规划 / 硬限位"), std::string::npos);
  EXPECT_EQ(script.find("j6_control/"), std::string::npos);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
