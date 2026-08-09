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

TEST(CalibrationUiWorkspaceInheritance,
     ChildCommandsDoNotResourceWorkspace) {
  const std::string source = ReadFile(LETBE_CALIBRATION_UI_SOURCE_PATH);
  ASSERT_FALSE(source.empty());
  EXPECT_EQ(source.find("source devel/setup.bash"), std::string::npos);
  EXPECT_NE(source.find("roslaunch orbbec_camera gemini_330_series.launch"),
            std::string::npos);
  EXPECT_NE(
      source.find(
          "ROS_NAMESPACE=/camera/color rosrun image_proc image_proc"),
      std::string::npos);
  EXPECT_NE(source.find("roslaunch xarm_bringup xarm6_server.launch"),
            std::string::npos);
  EXPECT_NE(source.find("roslaunch letbe full_system.launch"),
            std::string::npos);
  EXPECT_NE(source.find("::execl(\"/bin/bash\", \"bash\", \"-c\""),
            std::string::npos);
  EXPECT_EQ(source.find("::execl(\"/bin/bash\", \"bash\", \"-lc\""),
            std::string::npos);
}

TEST(CalibrationUiWorkspaceInheritance,
     LegacyWorkspaceArgumentDefaultsEmpty) {
  const std::string launch = ReadFile(LETBE_CALIBRATION_UI_LAUNCH_PATH);
  ASSERT_FALSE(launch.empty());
  EXPECT_NE(launch.find("<arg name=\"workspace_root\" default=\"\"/>"),
            std::string::npos);
  EXPECT_EQ(launch.find("default=\"/home/lhy/xarm_ws\""),
            std::string::npos);
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
