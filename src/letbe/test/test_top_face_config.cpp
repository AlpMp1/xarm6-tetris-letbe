#include <gtest/gtest.h>

#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "letbe/runtime_config.h"

namespace letbe {
namespace {

struct RuntimeConfigCase {
  const char* path;
  std::function<void(AppConfig*)> mutate;
};

void ExpectInvalidRuntimeConfig(const RuntimeConfigCase& test_case) {
  AppConfig config;
  test_case.mutate(&config);
  std::string error;
  EXPECT_FALSE(ValidateRuntimeConfig(config, &error)) << test_case.path;
  EXPECT_NE(error.find(test_case.path), std::string::npos)
      << test_case.path << ": " << error;
}

TEST(TopFaceConfigTest, DefaultConfigIsValid) {
  TopFaceRefineConfig config;
  std::string error;
  EXPECT_TRUE(ValidateTopFaceRefineConfig(config, &error)) << error;
  EXPECT_EQ(config.method, TopFaceRefineMethod::kHsv);
  EXPECT_EQ(config.yolo.service_name, "/letbe/yolo_top_face_refine");
}

TEST(TopFaceConfigTest, AllowsYoloWhenModelAndServiceAreConfigured) {
  TopFaceRefineConfig config;
  config.method = TopFaceRefineMethod::kYolo;
  config.yolo.model_path = "/tmp/top-face.pt";
  config.yolo.service_name = "/letbe/yolo_top_face_refine";
  config.yolo.imgsz = 320;
  config.yolo.conf = 0.25;
  config.yolo.roi_expand_px = 18;
  std::string error;
  EXPECT_TRUE(ValidateTopFaceRefineConfig(config, &error)) << error;
}

TEST(TopFaceConfigTest, RejectsYoloWithoutModelPath) {
  TopFaceRefineConfig config;
  config.method = TopFaceRefineMethod::kYolo;
  config.yolo.model_path.clear();
  std::string error;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("model_path"), std::string::npos);
}

TEST(TopFaceConfigTest, RejectsEvenMorphologyKernel) {
  TopFaceRefineConfig config;
  config.close_kernel = 4;
  std::string error;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("close_kernel"), std::string::npos);
}

TEST(TopFaceConfigTest, RejectsInvalidRatioOrdering) {
  TopFaceRefineConfig config;
  config.coded_area_ratio_min = 1.1;
  config.coded_area_ratio_max = 0.9;
  std::string error;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("coded_area_ratio"), std::string::npos);
}

TEST(TopFaceConfigTest, RejectsInvalidHsvAndComponentRanges) {
  TopFaceRefineConfig config;
  config.highlight_v_max = 256;
  std::string error;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  config = TopFaceRefineConfig();
  config.min_largest_component_ratio = 1.01;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
}

TEST(TopFaceConfigTest, RejectsInvalidIntegerAndRadiusRanges) {
  TopFaceRefineConfig config;
  std::string error;

  config.roi_expand_px = -1;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("roi_expand_px"), std::string::npos);

  config = TopFaceRefineConfig();
  config.hist_h_bins = 0;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("hist_h_bins"), std::string::npos);

  config = TopFaceRefineConfig();
  config.red_h_radius = 180;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("red_h_radius"), std::string::npos);

  config = TopFaceRefineConfig();
  config.v_upper_radius = 256;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("v_upper_radius"), std::string::npos);

  config = TopFaceRefineConfig();
  config.open_kernel = 0;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("open_kernel"), std::string::npos);

  config = TopFaceRefineConfig();
  config.min_peak_pixels = 0;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("min_peak_pixels"), std::string::npos);
}

TEST(TopFaceConfigTest, RejectsRoiExpansionBeyondPracticalLimit) {
  TopFaceRefineConfig config;
  std::string error;

  config.roi_expand_px = kMaxTopFaceRoiExpandPx;
  EXPECT_TRUE(ValidateTopFaceRefineConfig(config, &error)) << error;

  config.roi_expand_px = kMaxTopFaceRoiExpandPx + 1;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("roi_expand_px"), std::string::npos);

  config.roi_expand_px = std::numeric_limits<int>::max();
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("roi_expand_px"), std::string::npos);
}

TEST(TopFaceConfigTest, RejectsHistogramBinsAboveHsvCardinality) {
  TopFaceRefineConfig config;
  std::string error;

  config.hist_h_bins = 180;
  config.hist_s_bins = 256;
  EXPECT_TRUE(ValidateTopFaceRefineConfig(config, &error)) << error;

  config.hist_h_bins = 181;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("hist_h_bins"), std::string::npos);

  config = TopFaceRefineConfig();
  config.hist_s_bins = 257;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("hist_s_bins"), std::string::npos);
}

TEST(TopFaceConfigTest, RejectsNonFiniteAndOutOfBoundsRatios) {
  TopFaceRefineConfig config;
  std::string error;

  config.min_peak_ratio = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("min_peak_ratio"), std::string::npos);

  config = TopFaceRefineConfig();
  config.max_second_component_ratio = -0.01;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("max_second_component_ratio"), std::string::npos);

  config = TopFaceRefineConfig();
  config.max_center_shift_short_side_ratio = 0.0;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("max_center_shift_short_side_ratio"), std::string::npos);

  config = TopFaceRefineConfig();
  config.square_area_ratio_min = 0.0;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("square_area_ratio_min"), std::string::npos);

  config = TopFaceRefineConfig();
  config.coded_shape_ratio_min = 0.0;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("coded_shape_ratio_min"), std::string::npos);

  config = TopFaceRefineConfig();
  config.coded_shape_ratio_min = 2.0;
  config.coded_shape_ratio_max = 1.9;
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("coded_shape_ratio"), std::string::npos);

  config = TopFaceRefineConfig();
  config.line_area_ratio_max = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(ValidateTopFaceRefineConfig(config, &error));
  EXPECT_NE(error.find("line_area_ratio_max"), std::string::npos);
}

TEST(TopFaceConfigTest, CameraDefaultsMatchGeminiBaseline) {
  CameraConfig config;
  EXPECT_DOUBLE_EQ(config.color_exposure, 15.0);
  EXPECT_DOUBLE_EQ(config.color_gain, 15.0);
}

TEST(RuntimeConfigTest, DefaultConfigIsValid) {
  AppConfig config;
  std::string error;
  EXPECT_TRUE(ValidateRuntimeConfig(config, &error)) << error;
}

TEST(RuntimeConfigTest, VisualTrayIsOptInByDefault) {
  const letbe::AppConfig config;
  EXPECT_FALSE(config.execution.use_visual_tray);
}

TEST(RuntimeConfigTest, RejectsNonFiniteEditableRuntimeFields) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::vector<RuntimeConfigCase> cases = {
      {"camera/color_exposure", [nan](AppConfig* c) { c->camera.color_exposure = nan; }},
      {"camera/color_gain", [nan](AppConfig* c) { c->camera.color_gain = nan; }},
      {"vision/contour_min_area", [nan](AppConfig* c) { c->vision.contour_min_area = nan; }},
      {"vision/contour_max_area", [nan](AppConfig* c) { c->vision.contour_max_area = nan; }},
      {"vision/square_ratio_min", [nan](AppConfig* c) { c->vision.square_ratio_min = nan; }},
      {"vision/square_ratio_max", [nan](AppConfig* c) { c->vision.square_ratio_max = nan; }},
      {"vision/coded_ratio_min", [nan](AppConfig* c) { c->vision.coded_ratio_min = nan; }},
      {"vision/coded_ratio_max", [nan](AppConfig* c) { c->vision.coded_ratio_max = nan; }},
      {"vision/line_ratio_min", [nan](AppConfig* c) { c->vision.line_ratio_min = nan; }},
      {"vision/line_ratio_max", [nan](AppConfig* c) { c->vision.line_ratio_max = nan; }},
      {"vision/code_sample_min_on_ratio", [nan](AppConfig* c) { c->vision.code_sample_min_on_ratio = nan; }},
      {"execution/standby_pose", [nan](AppConfig* c) { c->execution.standby_pose[2] = nan; }},
      {"execution/prepare_mvacc", [nan](AppConfig* c) { c->execution.prepare_mvacc = nan; }},
      {"execution/prepare_mvvelo", [nan](AppConfig* c) { c->execution.prepare_mvvelo = nan; }},
      {"execution/prepare_mvtime", [nan](AppConfig* c) { c->execution.prepare_mvtime = nan; }},
      {"execution/prepare_mvradii", [nan](AppConfig* c) { c->execution.prepare_mvradii = nan; }},
      {"execution/pick_x_offset_mm/yellow", [nan](AppConfig* c) { c->execution.yellow_pick_x_offset_mm = nan; }},
      {"execution/pick_x_offset_mm/purple", [nan](AppConfig* c) { c->execution.purple_pick_x_offset_mm = nan; }},
      {"execution/pick_x_offset_mm/green", [nan](AppConfig* c) { c->execution.green_pick_x_offset_mm = nan; }},
      {"execution/pick_x_offset_mm/blue", [nan](AppConfig* c) { c->execution.blue_pick_x_offset_mm = nan; }},
      {"execution/pick_x_offset_mm/orange", [nan](AppConfig* c) { c->execution.orange_pick_x_offset_mm = nan; }},
      {"execution/pick_x_offset_mm/brown", [nan](AppConfig* c) { c->execution.brown_pick_x_offset_mm = nan; }},
      {"execution/pick_x_offset_mm/red", [nan](AppConfig* c) { c->execution.red_pick_x_offset_mm = nan; }},
      {"move_service/up_height_mm", [nan](AppConfig* c) { c->move_service.up_height_mm = nan; }},
      {"move_service/approach_height_delta_mm", [nan](AppConfig* c) { c->move_service.approach_height_delta_mm = nan; }},
      {"move_service/move_mvacc", [nan](AppConfig* c) { c->move_service.move_mvacc = nan; }},
      {"move_service/move_mvvelo", [nan](AppConfig* c) { c->move_service.move_mvvelo = nan; }},
      {"move_service/move_mvtime", [nan](AppConfig* c) { c->move_service.move_mvtime = nan; }},
      {"move_service/move_mvradii", [nan](AppConfig* c) { c->move_service.move_mvradii = nan; }},
      {"move_service/suction_on_delay_sec", [nan](AppConfig* c) { c->move_service.suction_on_delay_sec = nan; }},
      {"move_service/suction_settle_sec", [nan](AppConfig* c) { c->move_service.suction_settle_sec = nan; }},
      {"move_service/suction_off_delay_sec", [nan](AppConfig* c) { c->move_service.suction_off_delay_sec = nan; }},
      {"move_service/release_settle_sec", [nan](AppConfig* c) { c->move_service.release_settle_sec = nan; }},
      {"move_service/place_release_above_delta_mm", [nan](AppConfig* c) { c->move_service.place_release_above_delta_mm = nan; }},
      {"move_service/place_release_above_dwell_sec", [nan](AppConfig* c) { c->move_service.place_release_above_dwell_sec = nan; }},
      {"move_service/pick_z_model/coefficients[last]", [nan](AppConfig* c) { c->move_service.pick_z_model.coefficients[2] = nan; }},
      {"move_service/place_z_model/coefficients[last]", [nan](AppConfig* c) { c->move_service.place_z_model.coefficients[2] = nan; }},
      {"path_optimization/translation_weight", [nan](AppConfig* c) { c->path_optimization.translation_weight = nan; }},
      {"path_optimization/rotation_weight", [nan](AppConfig* c) { c->path_optimization.rotation_weight = nan; }},
      {"path_optimization/translation_norm_mm", [nan](AppConfig* c) { c->path_optimization.translation_norm_mm = nan; }},
      {"path_optimization/rotation_norm_rad", [nan](AppConfig* c) { c->path_optimization.rotation_norm_rad = nan; }},
      {"advanced_strategy/max_search_time_sec", [nan](AppConfig* c) { c->strategy.advanced_max_search_time_sec = nan; }},
  };

  for (const RuntimeConfigCase& test_case : cases) {
    ExpectInvalidRuntimeConfig(test_case);
  }
}

TEST(RuntimeConfigTest, RejectsInvalidEditableNumericDomains) {
  const std::vector<RuntimeConfigCase> cases = {
      {"camera/color_exposure", [](AppConfig* c) { c->camera.color_exposure = -1.0; }},
      {"vision/kmeans_clusters", [](AppConfig* c) { c->vision.kmeans_clusters = 0; }},
      {"vision/kmeans_attempts", [](AppConfig* c) { c->vision.kmeans_attempts = 0; }},
      {"vision/erode_kernel_size", [](AppConfig* c) { c->vision.erode_kernel_size = -1; }},
      {"vision/contour_min_area", [](AppConfig* c) { c->vision.contour_min_area = -1.0; }},
      {"vision/contour_min_area", [](AppConfig* c) { c->vision.contour_min_area = c->vision.contour_max_area + 1.0; }},
      {"vision/square_ratio_min", [](AppConfig* c) { c->vision.square_ratio_min = 0.0; }},
      {"vision/coded_ratio_min", [](AppConfig* c) { c->vision.coded_ratio_min = c->vision.coded_ratio_max + 1.0; }},
      {"vision/line_ratio_min", [](AppConfig* c) { c->vision.line_ratio_min = c->vision.line_ratio_max + 1.0; }},
      {"vision/code_sample_margin_px", [](AppConfig* c) { c->vision.code_sample_margin_px = 50; }},
      {"vision/code_sample_min_on_ratio", [](AppConfig* c) { c->vision.code_sample_min_on_ratio = 1.01; }},
      {"vision/code_decode_max_hamming_distance", [](AppConfig* c) { c->vision.code_decode_max_hamming_distance = 7; }},
      {"vision/expected_total_targets", [](AppConfig* c) { c->vision.expected_total_targets = 0; }},
      {"execution/prepare_mvacc", [](AppConfig* c) { c->execution.prepare_mvacc = 0.0; }},
      {"execution/prepare_mvvelo", [](AppConfig* c) { c->execution.prepare_mvvelo = 0.0; }},
      {"execution/prepare_mvtime", [](AppConfig* c) { c->execution.prepare_mvtime = -0.1; }},
      {"execution/prepare_mvradii", [](AppConfig* c) { c->execution.prepare_mvradii = -0.1; }},
      {"execution/advanced_expected_total", [](AppConfig* c) { c->execution.advanced_expected_total = 36; }},
      {"move_service/up_height_mm", [](AppConfig* c) { c->move_service.up_height_mm = -0.1; }},
      {"move_service/approach_height_delta_mm", [](AppConfig* c) { c->move_service.approach_height_delta_mm = -0.1; }},
      {"move_service/move_mvacc", [](AppConfig* c) { c->move_service.move_mvacc = 0.0; }},
      {"move_service/move_mvvelo", [](AppConfig* c) { c->move_service.move_mvvelo = 0.0; }},
      {"move_service/move_mvtime", [](AppConfig* c) { c->move_service.move_mvtime = -0.1; }},
      {"move_service/move_mvradii", [](AppConfig* c) { c->move_service.move_mvradii = -0.1; }},
      {"move_service/suction_on_delay_sec", [](AppConfig* c) { c->move_service.suction_on_delay_sec = -0.1; }},
      {"move_service/suction_settle_sec", [](AppConfig* c) { c->move_service.suction_settle_sec = -0.1; }},
      {"move_service/suction_off_delay_sec", [](AppConfig* c) { c->move_service.suction_off_delay_sec = -0.1; }},
      {"move_service/release_settle_sec", [](AppConfig* c) { c->move_service.release_settle_sec = -0.1; }},
      {"move_service/place_release_above_delta_mm", [](AppConfig* c) { c->move_service.place_release_above_delta_mm = -0.1; }},
      {"move_service/place_release_above_dwell_sec", [](AppConfig* c) { c->move_service.place_release_above_dwell_sec = -0.1; }},
      {"path_optimization/translation_weight", [](AppConfig* c) { c->path_optimization.translation_weight = -0.1; }},
      {"path_optimization/rotation_weight", [](AppConfig* c) { c->path_optimization.rotation_weight = -0.1; }},
      {"path_optimization/translation_norm_mm", [](AppConfig* c) { c->path_optimization.translation_norm_mm = 0.0; }},
      {"path_optimization/rotation_norm_rad", [](AppConfig* c) { c->path_optimization.rotation_norm_rad = 0.0; }},
      {"required_strategy/min_colors_per_row", [](AppConfig* c) { c->strategy.required_min_colors_per_row = 0; }},
      {"advanced_strategy/beam_width", [](AppConfig* c) { c->strategy.advanced_beam_width = 0; }},
  };

  for (const RuntimeConfigCase& test_case : cases) {
    ExpectInvalidRuntimeConfig(test_case);
  }
}

TEST(RuntimeConfigTest, PreservesDocumentedUnlimitedSearchSentinels) {
  AppConfig config;
  config.strategy.advanced_max_expand_per_state = -1;
  config.strategy.advanced_max_search_nodes = 0;
  config.strategy.advanced_max_search_time_sec = 0.0;
  std::string error;
  EXPECT_TRUE(ValidateRuntimeConfig(config, &error)) << error;
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
