#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "letbe/calibration_config_writer.h"
#include "letbe/calibration_fit.h"

namespace {

namespace fs = std::filesystem;
using letbe::calibration::PlanarModel;
using letbe::calibration::TransformWriteResult;
using letbe::calibration::WriteTransformToConfig;

fs::path TestRoot(const std::string& name) {
  fs::path root = fs::temp_directory_path() / ("letbe_" + name);
  fs::remove_all(root);
  fs::create_directories(root);
  return root;
}

void WriteText(const fs::path& path, const std::string& text) {
  std::ofstream output(path);
  output << text;
}

std::string Slurp(const fs::path& path) {
  std::ifstream input(path);
  return std::string(std::istreambuf_iterator<char>(input),
                     std::istreambuf_iterator<char>());
}

const char* kConfigText = R"(camera:
  color_width: 1280

calibration:
  # keep pick comment
  pick_transform:
    type: "homography"
    coefficients:
      [1, 0, 10, 0, 1, 20, 0, 0, 1]

  # keep place comment
  place_transform:
    type: "affine"
    coefficients:
      [2, 0, 30, 0, 2, 40]

execution:
  dry_run: true
)";

TEST(CalibrationConfigWriterTest, ReplacesOnlyPickTransformBlock) {
  const fs::path config = TestRoot("config_pick") / "app.yaml";
  WriteText(config, kConfigText);

  TransformWriteResult result;
  std::string error;
  ASSERT_TRUE(WriteTransformToConfig(
      config, "pick_transform", PlanarModel::kAffine,
      {3.0, 0.0, 11.0, 0.0, 4.0, 22.0}, "unit", &result, &error))
      << error;

  const std::string text = Slurp(config);
  EXPECT_TRUE(fs::exists(result.backup_path));
  EXPECT_NE(text.find("pick_transform:\n    type: \"affine\""), std::string::npos);
  EXPECT_NE(text.find("[3.000000000000000, 0.000000000000000, 11.000000000000000"),
            std::string::npos);
  EXPECT_NE(text.find("# keep place comment"), std::string::npos);
  EXPECT_NE(text.find("place_transform:\n    type: \"affine\""), std::string::npos);
  EXPECT_NE(text.find("[2, 0, 30, 0, 2, 40]"), std::string::npos);
}

TEST(CalibrationConfigWriterTest, ReplacesOnlyPlaceTransformBlock) {
  const fs::path config = TestRoot("config_place") / "app.yaml";
  WriteText(config, kConfigText);

  TransformWriteResult result;
  std::string error;
  ASSERT_TRUE(WriteTransformToConfig(
      config, "place_transform", PlanarModel::kHomography,
      {1.0, 0.0, 1.0, 0.0, 1.0, 2.0, 0.001, -0.002, 1.0},
      "unit", &result, &error))
      << error;

  const std::string text = Slurp(config);
  EXPECT_NE(text.find("# keep pick comment"), std::string::npos);
  EXPECT_NE(text.find("pick_transform:\n    type: \"homography\""), std::string::npos);
  EXPECT_NE(text.find("[1, 0, 10, 0, 1, 20, 0, 0, 1]"), std::string::npos);
  EXPECT_NE(text.find("place_transform:\n    type: \"homography\""), std::string::npos);
  EXPECT_NE(text.find("0.001000000000000, -0.002000000000000"),
            std::string::npos);
}

TEST(CalibrationConfigWriterTest, RejectsInvalidTransformName) {
  const fs::path config = TestRoot("config_invalid") / "app.yaml";
  WriteText(config, kConfigText);

  TransformWriteResult result;
  std::string error;
  EXPECT_FALSE(WriteTransformToConfig(config, "pick_z_model", PlanarModel::kAffine,
                                      {1.0, 0.0, 0.0, 0.0, 1.0, 0.0},
                                      "unit", &result, &error));
  EXPECT_NE(error.find("unsupported transform"), std::string::npos);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
