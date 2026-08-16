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

TEST(CalibrationUiTransferControlsTest, ExposesTopFaceBackendSelection) {
  const std::string source = ReadFile(LETBE_UI_NODE_SOURCE_PATH);
  const std::string run_script = ReadFile(LETBE_RUN_JS_PATH);
  ExpectContains(source, "vision/top_face_refine/method");
  ExpectContains(source, "vision/top_face_refine/yolo/model_path");
  ExpectContains(source, "vision/top_face_refine/yolo/fallback_to_hsv");
  ExpectContains(run_script, "vision/top_face_refine/method");
  ExpectContains(source, "顶面精修方式");
}

TEST(CalibrationUiTransferControlsTest, ExposesManualAnnotationPreview) {
  const std::string source = ReadFile(LETBE_UI_NODE_SOURCE_PATH);
  const std::string html = ReadFile(LETBE_RUN_HTML_PATH);
  const std::string script = ReadFile(LETBE_RUN_JS_PATH);
  ExpectContains(source, "/api/manual-annotations/save");
  ExpectContains(html, "人工修正：LabelMe 草稿");
  EXPECT_EQ(html.find("id=\"manualOverlay\""), std::string::npos);
  ExpectContains(script, "buildManualLabelmePayload");
  ExpectContains(script, "manualPolygonGeometry");
}

TEST(CalibrationUiTransferControlsTest, ExposesLabelmeDraftExport) {
  const std::string source = ReadFile(LETBE_UI_NODE_SOURCE_PATH);
  const std::string html = ReadFile(LETBE_RUN_HTML_PATH);
  const std::string script = ReadFile(LETBE_RUN_JS_PATH);
  ExpectContains(source, "/api/manual-annotations/export-labelme-draft");
  ExpectContains(source, "VisionPipeline pipeline(draft_config)");
  ExpectContains(source, "pipeline.ProcessDetectionsOnly");
  ExpectContains(source, "draft_config.vision.mirror_image = false");
  EXPECT_EQ(source.find("视觉管线初始化失败"), std::string::npos);
  ExpectContains(html, "id=\"exportLabelmeDraft\"");
  ExpectContains(html, "打开 LabelMe");
  ExpectContains(script, "labelmeDraftCommand");
  ExpectContains(script, "/api/manual-annotations/export-labelme-draft");
}

TEST(CalibrationUiTransferControlsTest, PreventsStaleRunJavascriptCache) {
  const std::string source = ReadFile(LETBE_UI_NODE_SOURCE_PATH);
  const std::string html = ReadFile(LETBE_RUN_HTML_PATH);
  ExpectContains(source, "Cache-Control");
  ExpectContains(source, "no-store");
  ExpectContains(html, "src=\"/run.js?v=");
}

TEST(CalibrationUiTransferControlsTest, LabelmeDraftExportShowsImmediateStatus) {
  const std::string html = ReadFile(LETBE_RUN_HTML_PATH);
  const std::string script = ReadFile(LETBE_RUN_JS_PATH);
  ExpectContains(html, "id=\"labelmeDraftStatus\"");
  ExpectContains(html, "type=\"button\" class=\"primary\">导出 LabelMe 草稿");
  ExpectContains(script, "正在导出 LabelMe 草稿");
  ExpectContains(script, "导出失败：");
}

TEST(CalibrationUiTransferControlsTest, ExposesLabelmeCorrectionExecutionFlow) {
  const std::string source = ReadFile(LETBE_UI_NODE_SOURCE_PATH);
  const std::string html = ReadFile(LETBE_RUN_HTML_PATH);
  const std::string script = ReadFile(LETBE_RUN_JS_PATH);
  const std::string planner = ReadFile(LETBE_PLANNER_SOURCE_PATH);
  const std::string launch = ReadFile(LETBE_FULL_SYSTEM_LAUNCH_PATH);

  ExpectContains(source, "/api/manual-annotations/load-labelme-result");
  ExpectContains(source, "/api/run/manual-required/start");
  ExpectContains(source, "manual_labelme_path:=");
  ExpectContains(source, "form.erase(\"manual_labelme_path\")");
  ExpectContains(html, "id=\"loadLabelmeResult\"");
  ExpectContains(html, "id=\"startManualRequired\"");
  ExpectContains(script, "/api/manual-annotations/load-labelme-result");
  ExpectContains(script, "/api/run/manual-required/start");
  ExpectContains(planner, "manual_labelme_path_");
  ExpectContains(planner, "LoadManualLabelmeTargets");
  ExpectContains(launch, "manual_labelme_path");
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
