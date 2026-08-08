#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "letbe/runtime_config_writer.h"

namespace {

namespace fs = std::filesystem;
using letbe::runtime_config_writer::ConfigPatch;
using letbe::runtime_config_writer::ConfigValue;
using letbe::runtime_config_writer::ConfigWriteResult;
using letbe::runtime_config_writer::ValueType;
using letbe::runtime_config_writer::WriteRuntimeConfig;

fs::path TestRoot(const std::string& name) {
  fs::path root = fs::temp_directory_path() / ("letbe_runtime_" + name);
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

std::string ScalarAfter(const std::string& text, const std::string& prefix) {
  const std::size_t begin = text.find(prefix);
  EXPECT_NE(begin, std::string::npos);
  if (begin == std::string::npos) {
    return "";
  }
  const std::size_t value_begin = begin + prefix.size();
  const std::size_t value_end = text.find('\n', value_begin);
  return text.substr(value_begin, value_end - value_begin);
}

double ParseScalarAfter(const std::string& text, const std::string& prefix) {
  const std::string scalar = ScalarAfter(text, prefix);
  std::size_t parsed_chars = 0;
  const double value = std::stod(scalar, &parsed_chars);
  EXPECT_EQ(parsed_chars, scalar.size());
  return value;
}

ConfigValue BoolValue(bool value) {
  ConfigValue out;
  out.type = ValueType::kBool;
  out.bool_value = value;
  return out;
}

ConfigValue IntValue(int value) {
  ConfigValue out;
  out.type = ValueType::kInt;
  out.int_value = value;
  return out;
}

ConfigValue DoubleValue(double value) {
  ConfigValue out;
  out.type = ValueType::kDouble;
  out.double_value = value;
  return out;
}

ConfigValue StringValue(const std::string& value) {
  ConfigValue out;
  out.type = ValueType::kString;
  out.string_value = value;
  return out;
}

ConfigValue DoubleArrayValue(std::vector<double> value) {
  ConfigValue out;
  out.type = ValueType::kDoubleArray;
  out.double_array = std::move(value);
  return out;
}

ConfigValue StringArrayValue(std::vector<std::string> value) {
  ConfigValue out;
  out.type = ValueType::kStringArray;
  out.string_array = std::move(value);
  return out;
}

const char* kConfigText = R"(camera:
  # keep camera comment
  color_exposure: 15
  color_gain: 15

robot:
  ip_address: ""
  connect_timeout_sec: 15.0
  state_freshness_sec: 1.0

vision:
  # keep vision comment
  use_kmeans: true
  erode_kernel_size: 2
  contour_min_area: 2000.0
  square_ratio_min: 0.7
  square_ratio_max: 1.3
  top_face_refine:
    # keep top-face comment
    enabled: true
    required: true
    roi_expand_px: 10
    highlight_v_max: 230
    close_kernel: 5
    coded_shape_ratio_min: 1.2
    coded_shape_ratio_max: 1.8

execution:
  task_entry_mode: "required"
  prepare_mvacc: 100.0
  advanced_expected_total: 0
  advanced_color_order: []
  standby_pose: [330.0, 0.0, 485.0, 3.14, 0.0, 0.0]
  pick_x_offset_mm:
    yellow: 0.0
    red: 0.0

move_service:
  up_height_mm: 130.0
  suction_enabled: true
  pick_z_model:
    type: "quadratic"
    coefficients: [1.0, 2.0, 3.0, 4.0, 5.0, 96.899]
  place_z_model:
    type: "plane"
    coefficients: [0.1, 0.2, 114.486]

path_optimization:
  enabled: true
  mode: "assignment_only"
  translation_weight: 0.2
  rotation_weight: 0.8

yaw_continuity:
  enabled: false

j6_control:
  safety_enabled: true
  auto_unwind_enabled: true
  continuity_enabled: true
  formal_run_requires_safety: true
  center_deg: 0.0
  planning_limit_deg: 150.0
  hard_limit_deg: 180.0
  prediction_margin_deg: 20.0
  unwind_target_deg: 0.0
  unwind_speed_deg_s: 60.0
  unwind_acc_deg_s2: 180.0
  unwind_tolerance_deg: 3.0
  unwind_timeout_sec: 8.0
  feedback_timeout_sec: 1.0
  cartesian_sample_translation_mm: 20.0
  cartesian_sample_rotation_deg: 5.0

transfer_motion:
  enabled: false
  mode: "cartesian"
  preflight_enabled: true
  fallback_before_pick: true
  joint_speed_deg_s: 60.0
  joint_acc_deg_s2: 180.0
  joint_tolerance_deg: 2.0
  timeout_sec: 12.0
  max_joint_jump_deg: 120.0

advanced_strategy:
  mode: "row_fullness"
  beam_width: 500
  fallback_to_support_first: true
)";

TEST(RuntimeConfigWriterTest, UpdatesScalarAndKeepsComments) {
  const fs::path config = TestRoot("scalar") / "app.yaml";
  WriteText(config, kConfigText);

  ConfigWriteResult result;
  std::string error;
  ASSERT_TRUE(WriteRuntimeConfig(
      config,
      {ConfigPatch{"vision/erode_kernel_size", IntValue(3)},
       ConfigPatch{"vision/use_kmeans", BoolValue(false)},
       ConfigPatch{"path_optimization/mode", StringValue("legacy")}},
      "unit", &result, &error))
      << error;

  const std::string text = Slurp(config);
  EXPECT_TRUE(fs::exists(result.backup_path));
  EXPECT_NE(text.find("# keep vision comment"), std::string::npos);
  EXPECT_NE(text.find("  erode_kernel_size: 3"), std::string::npos);
  EXPECT_NE(text.find("  use_kmeans: false"), std::string::npos);
  EXPECT_NE(text.find("  mode: \"legacy\""), std::string::npos);
}

TEST(RuntimeConfigWriterTest, UpdatesVisualTrayBoolean) {
  const fs::path config = TestRoot("visual_tray") / "app.yaml";
  WriteText(config,
            "execution:\n"
            "  # keep visual tray comment\n"
            "  use_visual_tray: false\n"
            "  dry_run: true\n");

  ConfigWriteResult result;
  std::string error;
  ASSERT_TRUE(WriteRuntimeConfig(
      config,
      {ConfigPatch{"execution/use_visual_tray", BoolValue(true)}},
      "unit", &result, &error))
      << error;

  const std::string text = Slurp(config);
  EXPECT_NE(text.find("# keep visual tray comment"), std::string::npos);
  EXPECT_NE(text.find("use_visual_tray: true"), std::string::npos);
  EXPECT_NE(text.find("dry_run: true"), std::string::npos);
}

TEST(RuntimeConfigWriterTest, UpdatesInlineArray) {
  const fs::path config = TestRoot("array") / "app.yaml";
  WriteText(config, kConfigText);

  ConfigWriteResult result;
  std::string error;
  ASSERT_TRUE(WriteRuntimeConfig(
      config,
      {ConfigPatch{"execution/standby_pose",
                   DoubleArrayValue({331.0, 1.0, 486.0, 3.14, 0.0, 0.1})},
       ConfigPatch{"execution/advanced_color_order",
                   StringArrayValue({"RED", "BLUE", "ORANGE"})}},
      "unit", &result, &error))
      << error;

  const std::string text = Slurp(config);
  EXPECT_NE(text.find("  standby_pose: [331.0, 1.0, 486.0, 3.14, 0.0, 0.1]"),
            std::string::npos);
  EXPECT_NE(text.find("  advanced_color_order: [\"RED\", \"BLUE\", \"ORANGE\"]"),
            std::string::npos);
}

TEST(RuntimeConfigWriterTest, UpdatesNestedMapValue) {
  const fs::path config = TestRoot("nested") / "app.yaml";
  WriteText(config, kConfigText);

  ConfigWriteResult result;
  std::string error;
  ASSERT_TRUE(WriteRuntimeConfig(
      config,
      {ConfigPatch{"execution/pick_x_offset_mm/yellow", DoubleValue(-1.25)},
       ConfigPatch{"execution/pick_x_offset_mm/red", DoubleValue(0.5)}},
      "unit", &result, &error))
      << error;

  const std::string text = Slurp(config);
  EXPECT_NE(text.find("    yellow: -1.25"), std::string::npos);
  EXPECT_NE(text.find("    red: 0.5"), std::string::npos);
}

TEST(RuntimeConfigWriterTest, UpdatesCameraAndTopFaceNestedValuesInPlace) {
  const fs::path config = TestRoot("camera_top_face") / "app.yaml";
  WriteText(config, kConfigText);

  ConfigWriteResult result;
  std::string error;
  ASSERT_TRUE(WriteRuntimeConfig(
      config,
      {ConfigPatch{"camera/color_exposure", DoubleValue(18.0)},
       ConfigPatch{"camera/color_gain", DoubleValue(17.0)},
       ConfigPatch{"vision/top_face_refine/highlight_v_max", IntValue(225)},
       ConfigPatch{"vision/top_face_refine/close_kernel", IntValue(7)},
       ConfigPatch{"vision/top_face_refine/coded_shape_ratio_min",
                   DoubleValue(1.1)},
       ConfigPatch{"vision/top_face_refine/coded_shape_ratio_max",
                   DoubleValue(1.9)}},
      "unit", &result, &error))
      << error;

  const std::string text = Slurp(config);
  EXPECT_NE(text.find("# keep camera comment"), std::string::npos);
  EXPECT_NE(text.find("  color_exposure: 18"), std::string::npos);
  EXPECT_NE(text.find("  color_gain: 17"), std::string::npos);
  EXPECT_NE(text.find("# keep top-face comment"), std::string::npos);
  EXPECT_NE(text.find("    enabled: true"), std::string::npos);
  EXPECT_NE(text.find("    required: true"), std::string::npos);
  EXPECT_NE(text.find("    roi_expand_px: 10"), std::string::npos);
  EXPECT_NE(text.find("    highlight_v_max: 225"), std::string::npos);
  EXPECT_NE(text.find("    close_kernel: 7"), std::string::npos);
  EXPECT_NE(text.find("    coded_shape_ratio_min: 1.1"), std::string::npos);
  EXPECT_NE(text.find("    coded_shape_ratio_max: 1.9"), std::string::npos);
}

TEST(RuntimeConfigWriterTest, RoundTripsTinyPositiveDoubleWithoutRoundingToZero) {
  const fs::path config = TestRoot("tiny_double") / "app.yaml";
  WriteText(config, kConfigText);
  constexpr double kTinyPositive = 4e-13;

  ConfigWriteResult result;
  std::string error;
  ASSERT_TRUE(WriteRuntimeConfig(
      config,
      {ConfigPatch{"execution/prepare_mvacc", DoubleValue(kTinyPositive)}},
      "unit", &result, &error))
      << error;

  // Reload the generated YAML text and parse the numeric scalar just as a
  // subsequent process would. A valid finite double must survive exactly.
  const double reloaded =
      ParseScalarAfter(Slurp(config), "  prepare_mvacc: ");
  EXPECT_GT(reloaded, 0.0);
  EXPECT_EQ(reloaded, kTinyPositive);
  EXPECT_EQ(ScalarAfter(Slurp(config), "  prepare_mvacc: "), "4.0e-13");
}

TEST(RuntimeConfigWriterTest, UpdatesOnlyLastZCoefficient) {
  const fs::path config = TestRoot("zlast") / "app.yaml";
  WriteText(config, kConfigText);

  ConfigWriteResult result;
  std::string error;
  ASSERT_TRUE(WriteRuntimeConfig(
      config,
      {ConfigPatch{"move_service/pick_z_model/coefficients[last]",
                   DoubleValue(95.5)},
       ConfigPatch{"move_service/place_z_model/coefficients[last]",
                   DoubleValue(116.25)}},
      "unit", &result, &error))
      << error;

  const std::string text = Slurp(config);
  EXPECT_NE(text.find("    coefficients: [1.0, 2.0, 3.0, 4.0, 5.0, 95.5]"),
            std::string::npos);
  EXPECT_NE(text.find("    coefficients: [0.1, 0.2, 116.25]"),
            std::string::npos);
}

TEST(RuntimeConfigWriterTest, RejectsUnknownPath) {
  const fs::path config = TestRoot("reject") / "app.yaml";
  WriteText(config, kConfigText);

  ConfigWriteResult result;
  std::string error;
  EXPECT_FALSE(WriteRuntimeConfig(
      config,
      {ConfigPatch{"calibration/pick_transform/coefficients", DoubleValue(1.0)}},
      "unit", &result, &error));
  EXPECT_NE(error.find("unsupported runtime config path"), std::string::npos);
}

TEST(RuntimeConfigWriterTest, RejectsRemovedLegacyJ6GuardPaths) {
  const std::vector<std::string> removed_paths = {
      "yaw_continuity/j6_guard_enabled",
      "yaw_continuity/j6_feedback_required",
      "yaw_continuity/j6_feedback_max_age_sec",
      "yaw_continuity/j6_reset_threshold_rad",
      "yaw_continuity/j6_abort_threshold_rad",
      "yaw_continuity/j6_neutral_pick_yaw_rad",
  };
  for (const std::string& path : removed_paths) {
    const fs::path config = TestRoot("removed_j6_guard") / "app.yaml";
    WriteText(config, kConfigText);
    ConfigWriteResult result;
    std::string error;
    EXPECT_FALSE(WriteRuntimeConfig(
        config, {ConfigPatch{path, DoubleValue(1.0)}}, "unit", &result,
        &error))
        << path;
    EXPECT_NE(error.find("unsupported runtime config path"), std::string::npos)
        << path << ": " << error;
  }
}

TEST(RuntimeConfigWriterTest, RejectsEveryDeprecatedFlatTopFacePath) {
  const std::vector<std::string> deprecated_paths = {
      "vision/top_face_refine_green_enabled",
      "vision/top_face_refine_blue_enabled",
      "vision/top_face_refine_brown_enabled",
      "vision/top_face_refine_roi_expand_px",
      "vision/top_face_refine_v_percentile",
      "vision/top_face_refine_v_offset",
      "vision/top_face_refine_s_min",
      "vision/top_face_refine_s_max",
      "vision/top_face_refine_h_min",
      "vision/top_face_refine_h_max",
      "vision/top_face_refine_open_kernel_size",
      "vision/top_face_refine_close_kernel_size",
      "vision/top_face_refine_area_ratio_min",
      "vision/top_face_refine_area_ratio_max",
      "vision/top_face_refine_ratio_min",
      "vision/top_face_refine_ratio_max",
  };

  for (const std::string& path : deprecated_paths) {
    const fs::path config = TestRoot("deprecated") / "app.yaml";
    WriteText(config, kConfigText);
    ConfigWriteResult result;
    std::string error;
    EXPECT_FALSE(WriteRuntimeConfig(
        config, {ConfigPatch{path, DoubleValue(1.0)}}, "unit", &result,
        &error))
        << path;
    EXPECT_NE(error.find("unsupported runtime config path"), std::string::npos)
        << path << ": " << error;
  }
}

TEST(RuntimeConfigWriterTest, RejectsInvalidCameraExposureAndGain) {
  const std::vector<ConfigPatch> invalid_patches = {
      ConfigPatch{"camera/color_exposure", DoubleValue(-0.1)},
      ConfigPatch{"camera/color_exposure",
                  DoubleValue(std::numeric_limits<double>::infinity())},
      ConfigPatch{"camera/color_gain",
                  DoubleValue(std::numeric_limits<double>::quiet_NaN())},
  };

  for (const ConfigPatch& patch : invalid_patches) {
    const fs::path config = TestRoot("invalid_camera") / "app.yaml";
    WriteText(config, kConfigText);
    ConfigWriteResult result;
    std::string error;
    EXPECT_FALSE(WriteRuntimeConfig(config, {patch}, "unit", &result, &error));
    EXPECT_NE(error.find("finite non-negative"), std::string::npos)
        << patch.path << ": " << error;
  }
}

TEST(RuntimeConfigWriterTest, RejectsNonFiniteScalarWithoutMutatingFile) {
  const std::vector<double> invalid_values = {
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(),
  };

  for (std::size_t i = 0; i < invalid_values.size(); ++i) {
    const fs::path config =
        TestRoot("nonfinite_scalar_" + std::to_string(i)) / "app.yaml";
    WriteText(config, kConfigText);
    const std::string before = Slurp(config);
    ConfigWriteResult result;
    std::string error;

    EXPECT_FALSE(WriteRuntimeConfig(
        config,
        {ConfigPatch{"vision/contour_min_area",
                     DoubleValue(invalid_values[i])}},
        "unit", &result, &error));
    EXPECT_NE(error.find("finite"), std::string::npos) << error;
    EXPECT_EQ(Slurp(config), before);
    EXPECT_FALSE(fs::exists(config.string() + ".bak.unit"));
  }
}

TEST(RuntimeConfigWriterTest, RejectsNonFiniteArrayWithoutMutatingFile) {
  const std::vector<double> invalid_values = {
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(),
  };

  for (std::size_t i = 0; i < invalid_values.size(); ++i) {
    const fs::path config =
        TestRoot("nonfinite_array_" + std::to_string(i)) / "app.yaml";
    WriteText(config, kConfigText);
    const std::string before = Slurp(config);
    ConfigWriteResult result;
    std::string error;

    EXPECT_FALSE(WriteRuntimeConfig(
        config,
        {ConfigPatch{"execution/standby_pose",
                     DoubleArrayValue(
                         {330.0, 0.0, invalid_values[i], 3.14, 0.0, 0.0})}},
        "unit", &result, &error));
    EXPECT_NE(error.find("finite"), std::string::npos) << error;
    EXPECT_EQ(Slurp(config), before);
    EXPECT_FALSE(fs::exists(config.string() + ".bak.unit"));
  }
}

TEST(RuntimeConfigWriterTest, WritesEveryJ6TransferAndConnectionPath) {
  const fs::path config = TestRoot("j6_transfer") / "app.yaml";
  WriteText(config, kConfigText);

  const std::vector<ConfigPatch> patches = {
      {"robot/connect_timeout_sec", DoubleValue(16.0)},
      {"robot/state_freshness_sec", DoubleValue(1.5)},
      {"j6_control/safety_enabled", BoolValue(false)},
      {"j6_control/auto_unwind_enabled", BoolValue(false)},
      {"j6_control/continuity_enabled", BoolValue(false)},
      {"j6_control/formal_run_requires_safety", BoolValue(false)},
      {"j6_control/center_deg", DoubleValue(1.0)},
      {"j6_control/planning_limit_deg", DoubleValue(149.0)},
      {"j6_control/hard_limit_deg", DoubleValue(179.0)},
      {"j6_control/prediction_margin_deg", DoubleValue(19.0)},
      {"j6_control/unwind_target_deg", DoubleValue(1.0)},
      {"j6_control/unwind_speed_deg_s", DoubleValue(75.0)},
      {"j6_control/unwind_acc_deg_s2", DoubleValue(200.0)},
      {"j6_control/unwind_tolerance_deg", DoubleValue(2.5)},
      {"j6_control/unwind_timeout_sec", DoubleValue(7.0)},
      {"j6_control/feedback_timeout_sec", DoubleValue(0.8)},
      {"j6_control/cartesian_sample_translation_mm", DoubleValue(15.0)},
      {"j6_control/cartesian_sample_rotation_deg", DoubleValue(4.0)},
      {"transfer_motion/enabled", BoolValue(true)},
      {"transfer_motion/mode", StringValue("joint_ik")},
      {"transfer_motion/preflight_enabled", BoolValue(false)},
      {"transfer_motion/fallback_before_pick", BoolValue(false)},
      {"transfer_motion/joint_speed_deg_s", DoubleValue(75.0)},
      {"transfer_motion/joint_acc_deg_s2", DoubleValue(210.0)},
      {"transfer_motion/joint_tolerance_deg", DoubleValue(1.5)},
      {"transfer_motion/timeout_sec", DoubleValue(10.0)},
      {"transfer_motion/max_joint_jump_deg", DoubleValue(100.0)},
  };

  ConfigWriteResult result;
  std::string error;
  ASSERT_TRUE(WriteRuntimeConfig(config, patches, "unit", &result, &error))
      << error;

  const std::string text = Slurp(config);
  EXPECT_NE(text.find("  connect_timeout_sec: 16"), std::string::npos);
  EXPECT_NE(text.find("  safety_enabled: false"), std::string::npos);
  EXPECT_NE(text.find("  unwind_speed_deg_s: 75"), std::string::npos);
  EXPECT_NE(text.find("  mode: \"joint_ik\""), std::string::npos);
  EXPECT_NE(text.find("  fallback_before_pick: false"), std::string::npos);
  EXPECT_DOUBLE_EQ(ParseScalarAfter(text, "  max_joint_jump_deg: "), 100.0);
}

TEST(RuntimeConfigWriterTest, RejectsUnsafeJ6LimitsWithoutMutatingFile) {
  const std::vector<ConfigPatch> invalid_patches = {
      {"j6_control/hard_limit_deg", DoubleValue(360.1)},
      {"j6_control/unwind_speed_deg_s", DoubleValue(120.1)},
  };

  for (std::size_t i = 0; i < invalid_patches.size(); ++i) {
    const fs::path config =
        TestRoot("unsafe_j6_" + std::to_string(i)) / "app.yaml";
    WriteText(config, kConfigText);
    const std::string before = Slurp(config);
    ConfigWriteResult result;
    std::string error;

    EXPECT_FALSE(WriteRuntimeConfig(
        config, {invalid_patches[i]}, "unit", &result, &error));
    EXPECT_NE(error.find("safe range"), std::string::npos) << error;
    EXPECT_EQ(Slurp(config), before);
    EXPECT_FALSE(fs::exists(config.string() + ".bak.unit"));
  }
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
