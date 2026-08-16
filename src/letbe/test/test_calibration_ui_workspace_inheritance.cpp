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

TEST(CalibrationUiWorkspaceInheritance, WorkspaceArgumentDefaultsEmpty) {
  const std::string launch = ReadFile(LETBE_CALIBRATION_UI_LAUNCH_PATH);
  ASSERT_FALSE(launch.empty());
  EXPECT_NE(launch.find("<arg name=\"workspace_root\" default=\"\"/>"),
            std::string::npos);
  EXPECT_EQ(launch.find("default=\"/home/"), std::string::npos);
}

TEST(CalibrationUiWorkspaceInheritance,
     LabelmeDraftJsonKeepsValidCommaSeparatedTail) {
  // LabelMe drafts are hand-serialized into JSON.  A missing comma anywhere in
  // the tail (imagePath/imageData/imageHeight/imageWidth/letbe_expected_total)
  // corrupts every draft that LabelMe then refuses to open.  Guard the literal
  // comma on the imageWidth line so a future edit that shifts the tail fields
  // cannot silently break the JSON again.
  const std::string source = ReadFile(LETBE_CALIBRATION_UI_SOURCE_PATH);
  ASSERT_FALSE(source.empty());
  EXPECT_NE(source.find("result.working_image.cols << \",\\n\""),
            std::string::npos)
      << "imageWidth line must keep its trailing comma before "
         "letbe_expected_total";
  EXPECT_NE(source.find("\\\"letbe_expected_total\\\""),
            std::string::npos);
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
