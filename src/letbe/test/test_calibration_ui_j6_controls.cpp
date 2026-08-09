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

TEST(CalibrationUiJ6ControlsTest, DescribesOneContinuityMasterSwitch) {
  const std::string source = ReadFile(LETBE_UI_NODE_SOURCE_PATH);

  ExpectContains(source, "连续角总开关");
  ExpectContains(source, "等价角选择");
  ExpectContains(source, "整轮连续角规划");
  ExpectContains(source, "吸取前自动解缠");
  ExpectContains(source, "关闭后硬限位保护仍开启");
}

TEST(CalibrationUiJ6ControlsTest, ShowsContinuityPlanningState) {
  const std::string html = ReadFile(LETBE_RUN_HTML_PATH);
  const std::string script = ReadFile(LETBE_RUN_JS_PATH);

  ExpectContains(html, "id=\"continuityPlanState\"");
  ExpectContains(script, "function updateContinuityControls()");
  ExpectContains(script, "j6_control/continuity_enabled");
  ExpectContains(script, "j6_control/auto_unwind_enabled");
  ExpectContains(script, "j6_control/unwind_target_deg");
  ExpectContains(script, "j6_control/unwind_speed_deg_s");
  ExpectContains(script, "j6_control/unwind_acc_deg_s2");
  ExpectContains(script, "j6_control/unwind_tolerance_deg");
  ExpectContains(script, "j6_control/unwind_timeout_sec");
  ExpectContains(script, "input.disabled = !!master && !master.checked");
}

TEST(CalibrationUiJ6ControlsTest, ReportsDisabledAndPreflightStates) {
  const std::string script = ReadFile(LETBE_RUN_JS_PATH);

  ExpectContains(script, "连续角已关闭（硬限位保护开启）");
  ExpectContains(script, "preflight");
  ExpectContains(script, "preflight_complete");
  ExpectContains(script, "preflight_failed");
  ExpectContains(script, "已开启，等待整轮预检");
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
