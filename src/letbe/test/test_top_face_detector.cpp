#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <numeric>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "letbe/runtime_config.h"
#include "letbe/top_face_refiner.h"
#include "letbe/types.h"

#define private public
#include "letbe/target.h"
#undef private

namespace letbe {
namespace {

constexpr int kCell = 40;

struct DetectorFixture {
  cv::Mat image;
  cv::Mat binary_mask;
};

cv::Scalar BgrFromHsv(unsigned char h, unsigned char s, unsigned char v) {
  cv::Mat hsv(1, 1, CV_8UC3, cv::Scalar(h, s, v));
  cv::Mat bgr;
  cv::cvtColor(hsv, bgr, cv::COLOR_HSV2BGR);
  const cv::Vec3b value = bgr.at<cv::Vec3b>(0, 0);
  return cv::Scalar(value[0], value[1], value[2]);
}

VisionConfig TestVisionConfig() {
  VisionConfig config;
  config.contour_min_area = 1000.0;
  config.contour_max_area = 50000.0;
  config.code_decode_repair_enabled = false;
  config.top_face_refine.close_kernel = 1;
  config.top_face_refine.open_kernel = 1;
  config.top_face_refine.min_candidate_pixels = 100;
  config.top_face_refine.min_peak_pixels = 20;
  config.top_face_refine.min_peak_ratio = 0.01;
  config.top_face_refine.square_area_ratio_min = 0.50;
  config.top_face_refine.coded_area_ratio_min = 0.50;
  config.top_face_refine.line_area_ratio_min = 0.50;
  config.top_face_refine.max_center_shift_short_side_ratio = 0.50;
  return config;
}

DetectorFixture MakeCodedFixture(int status_code, bool carve_code_sample) {
  DetectorFixture fixture;
  fixture.image = cv::Mat(200, 240, CV_8UC3, cv::Scalar::all(0));
  fixture.binary_mask = cv::Mat::zeros(fixture.image.size(), CV_8UC1);
  const cv::Point origin(60, 50);
  int bit = 0;
  for (int row = 0; row < 2; ++row) {
    for (int col = 0; col < 3; ++col) {
      if ((status_code & (1 << bit)) != 0) {
        const cv::Rect cell(origin.x + col * kCell,
                            origin.y + row * kCell, kCell, kCell);
        cv::rectangle(fixture.binary_mask, cell, cv::Scalar(255), cv::FILLED);
        cv::rectangle(fixture.image, cell, BgrFromHsv(60, 180, 120),
                      cv::FILLED);
      }
      ++bit;
    }
  }

  // The lower strip is the bright visible side. It remains in the formal
  // segmentation mask but is rejected by the strict V cutoff.
  const cv::Rect side(origin.x, origin.y + 2 * kCell - 10, 3 * kCell, 10);
  fixture.image(side).setTo(BgrFromHsv(60, 180, 245),
                            fixture.binary_mask(side));

  if (carve_code_sample) {
    // Open a bright notch from the top edge through the formal bit-2 sample.
    // The remaining dark top is connected and retains the same geometry, but
    // decoding the HSV-refined mask itself no longer yields legal code 30.
    const cv::Rect notch(origin.x + 2 * kCell + 12, origin.y, 16, 29);
    fixture.image(notch).setTo(BgrFromHsv(60, 180, 245),
                               fixture.binary_mask(notch));
  }
  return fixture;
}

DetectorFixture MakeOrangeFixture() {
  DetectorFixture fixture;
  fixture.image = cv::Mat(200, 240, CV_8UC3, cv::Scalar::all(0));
  fixture.binary_mask = cv::Mat::zeros(fixture.image.size(), CV_8UC1);
  const cv::Rect square(80, 50, 80, 80);
  cv::rectangle(fixture.binary_mask, square, cv::Scalar(255), cv::FILLED);
  cv::rectangle(fixture.image, square, BgrFromHsv(20, 180, 120), cv::FILLED);
  const cv::Rect side(square.x, square.y + square.height - 10, square.width, 10);
  fixture.image(side).setTo(BgrFromHsv(20, 180, 245));
  return fixture;
}

DetectorFixture MakeRedFixture() {
  DetectorFixture fixture;
  fixture.image = cv::Mat(200, 280, CV_8UC3, cv::Scalar::all(0));
  fixture.binary_mask = cv::Mat::zeros(fixture.image.size(), CV_8UC1);
  const cv::Rect line(40, 75, 200, 40);
  cv::rectangle(fixture.binary_mask, line, cv::Scalar(255), cv::FILLED);
  cv::rectangle(fixture.image, line, BgrFromHsv(0, 200, 120), cv::FILLED);
  const cv::Rect side(line.x, line.y + line.height - 5, line.width, 5);
  fixture.image(side).setTo(BgrFromHsv(0, 200, 245));
  return fixture;
}

std::size_t TargetCount(
    const std::map<PieceColor, std::vector<Target>>& targets) {
  std::size_t count = 0;
  for (const auto& entry : targets) {
    count += entry.second.size();
  }
  return count;
}

Target DetectOne(const TargetDetector& detector,
                 const DetectorFixture& fixture,
                 PieceColor expected_color,
                 cv::Mat* top_face_mask = nullptr) {
  cv::Mat local_top_face_mask =
      cv::Mat::zeros(fixture.binary_mask.size(), CV_8UC1);
  cv::Mat* output_mask =
      top_face_mask == nullptr ? &local_top_face_mask : top_face_mask;
  cv::Mat annotated = fixture.image.clone();
  const std::map<PieceColor, std::vector<Target>> targets = detector.Detect(
      fixture.binary_mask, fixture.image, &annotated, output_mask);
  const auto it = targets.find(expected_color);
  EXPECT_NE(it, targets.end()) << PieceColorToString(expected_color);
  if (it == targets.end() || it->second.empty()) {
    return Target();
  }
  EXPECT_EQ(it->second.size(), 1U) << PieceColorToString(expected_color);
  return it->second.front();
}

void ExpectSuccessfulRefinement(const Target& target) {
  EXPECT_TRUE(target.top_face.attempted);
  EXPECT_TRUE(target.top_face.success)
      << ToCString(target.top_face.failure_code) << ": "
      << target.top_face.failure_detail;
  EXPECT_EQ(target.top_face.failure_code, TopFaceFailureCode::kNone);
  EXPECT_EQ(target.top_face_refined, target.top_face.success);
  EXPECT_FALSE(target.top_face.refined_mask_roi.empty());
}

TEST(TopFaceDetectorTest, RefinesAllSevenManagedColors) {
  const TargetDetector detector(TestVisionConfig());
  struct CodedCase {
    int code;
    PieceColor color;
  };
  const std::vector<CodedCase> coded_cases = {
      {60, PieceColor::YELLOW}, {39, PieceColor::PURPLE},
      {30, PieceColor::GREEN},  {51, PieceColor::BLUE},
      {58, PieceColor::BROWN},
  };

  for (const CodedCase& item : coded_cases) {
    cv::Mat success_mask = cv::Mat::zeros(200, 240, CV_8UC1);
    const Target target = DetectOne(detector, MakeCodedFixture(item.code, false),
                                    item.color, &success_mask);
    ASSERT_EQ(target.color, item.color);
    ExpectSuccessfulRefinement(target);
    EXPECT_GT(cv::countNonZero(success_mask), 0)
        << PieceColorToString(item.color);
  }

  const Target orange =
      DetectOne(detector, MakeOrangeFixture(), PieceColor::ORANGE);
  ASSERT_EQ(orange.color, PieceColor::ORANGE);
  ExpectSuccessfulRefinement(orange);

  const Target red = DetectOne(detector, MakeRedFixture(), PieceColor::RED);
  ASSERT_EQ(red.color, PieceColor::RED);
  ExpectSuccessfulRefinement(red);
}

TEST(TopFaceDetectorTest, KeepsResolvedCodeAndOrientationAfterRefine) {
  const VisionConfig config = TestVisionConfig();
  const TargetDetector detector(config);
  const DetectorFixture fixture = MakeCodedFixture(39, false);
  const auto coarse_targets = detector.Detect(fixture.binary_mask, nullptr);
  ASSERT_EQ(coarse_targets.at(PieceColor::PURPLE).size(), 1U);
  const Target& coarse = coarse_targets.at(PieceColor::PURPLE).front();

  const Target refined = DetectOne(detector, fixture, PieceColor::PURPLE);

  ExpectSuccessfulRefinement(refined);
  EXPECT_EQ(refined.color, coarse.color);
  EXPECT_EQ(refined.raw_status_code, coarse.raw_status_code);
  EXPECT_EQ(refined.status_code, coarse.status_code);
  EXPECT_EQ(refined.updown, coarse.updown);
  EXPECT_EQ(refined.status_code, 39);
  EXPECT_TRUE(refined.updown);
  EXPECT_EQ(refined.top_face.coarse_raw_status_code, coarse.raw_status_code);
  EXPECT_EQ(refined.top_face.coarse_status_code, coarse.status_code);
  EXPECT_EQ(refined.top_face.coarse_updown, coarse.updown);
  EXPECT_EQ(refined.top_face.refined_raw_status_code, refined.raw_status_code);
  EXPECT_EQ(refined.top_face.refined_status_code, refined.status_code);
  EXPECT_EQ(refined.top_face.refined_updown, refined.updown);
  EXPECT_NEAR(refined.top_face.coarse_yaw_rad, coarse.yaw, 1e-9);
  EXPECT_NEAR(refined.top_face.refined_yaw_rad, refined.yaw, 1e-9);
  EXPECT_NEAR(refined.top_face.yaw_shift_rad,
              refined.yaw - coarse.yaw, 1e-9);
}

TEST(TopFaceDetectorTest, ReDecodesFromFormalBinaryMaskNotFilledHsvMask) {
  const TargetDetector detector(TestVisionConfig());
  const DetectorFixture fixture = MakeCodedFixture(30, true);

  const Target refined = DetectOne(detector, fixture, PieceColor::GREEN);

  ExpectSuccessfulRefinement(refined);
  EXPECT_EQ(refined.raw_status_code, 30);
  EXPECT_EQ(refined.status_code, 30);
  cv::Mat hsv_mask_full = cv::Mat::zeros(fixture.binary_mask.size(), CV_8UC1);
  refined.top_face.refined_mask_roi.copyTo(
      hsv_mask_full(refined.top_face.roi));
  Target hsv_decoded = refined;
  detector.SetCodeMat(hsv_mask_full, &hsv_decoded);
  EXPECT_FALSE(detector.DecodeStatus(&hsv_decoded));
}

TEST(TopFaceDetectorTest, KeepsFailedTargetForDiagnostics) {
  const VisionConfig config = TestVisionConfig();
  const TargetDetector detector(config);
  DetectorFixture fixture = MakeCodedFixture(51, false);
  fixture.image.setTo(BgrFromHsv(60, 180, 245), fixture.binary_mask);
  const auto coarse_targets = detector.Detect(fixture.binary_mask, nullptr);
  cv::Mat top_face_mask = cv::Mat::zeros(fixture.binary_mask.size(), CV_8UC1);

  const auto refined_targets = detector.Detect(
      fixture.binary_mask, fixture.image, nullptr, &top_face_mask);

  EXPECT_EQ(TargetCount(refined_targets), TargetCount(coarse_targets));
  ASSERT_EQ(refined_targets.at(PieceColor::BLUE).size(), 1U);
  const Target& target = refined_targets.at(PieceColor::BLUE).front();
  EXPECT_TRUE(target.top_face.attempted);
  EXPECT_FALSE(target.top_face.success);
  EXPECT_EQ(target.top_face.failure_code, TopFaceFailureCode::kHsvPeakTooSmall);
  EXPECT_EQ(target.top_face_refined, target.top_face.success);
  EXPECT_EQ(target.rect.center, target.coarse_rect.center);
  EXPECT_EQ(target.rect.size, target.coarse_rect.size);
  EXPECT_FLOAT_EQ(target.rect.angle, target.coarse_rect.angle);
  EXPECT_EQ(cv::countNonZero(top_face_mask), 0);
}

TEST(TopFaceDetectorTest, MarksCodeMismatchAsFailure) {
  const TargetDetector detector(TestVisionConfig());
  const DetectorFixture fixture = MakeCodedFixture(30, false);
  const auto coarse_targets = detector.Detect(fixture.binary_mask, nullptr);
  ASSERT_EQ(coarse_targets.at(PieceColor::GREEN).size(), 1U);
  Target target = coarse_targets.at(PieceColor::GREEN).front();
  target.status_code = 51;
  const cv::RotatedRect coarse_rect = target.rect;
  cv::Mat top_face_mask = cv::Mat::zeros(fixture.binary_mask.size(), CV_8UC1);

  EXPECT_FALSE(detector.TryRefineTopFace(
      fixture.image, fixture.binary_mask, &target, &top_face_mask));

  EXPECT_TRUE(target.top_face.attempted);
  EXPECT_FALSE(target.top_face.success);
  EXPECT_EQ(target.top_face.failure_code, TopFaceFailureCode::kCodeMismatch);
  EXPECT_EQ(target.top_face.coarse_status_code, 51);
  EXPECT_EQ(target.top_face.refined_status_code, 30);
  EXPECT_EQ(target.top_face_refined, target.top_face.success);
  EXPECT_EQ(target.rect.center, coarse_rect.center);
  EXPECT_EQ(target.rect.size, coarse_rect.size);
  EXPECT_FLOAT_EQ(target.rect.angle, coarse_rect.angle);
  EXPECT_EQ(cv::countNonZero(top_face_mask), 0);
}

TEST(TopFaceDetectorTest, RecomputesOrangeAndRedWithoutCallingCodedDecode) {
  const TargetDetector detector(TestVisionConfig());
  const Target orange =
      DetectOne(detector, MakeOrangeFixture(), PieceColor::ORANGE);
  const Target red = DetectOne(detector, MakeRedFixture(), PieceColor::RED);

  ExpectSuccessfulRefinement(orange);
  ExpectSuccessfulRefinement(red);
  EXPECT_EQ(orange.raw_status_code, 0);
  EXPECT_EQ(orange.status_code, 0);
  EXPECT_EQ(red.raw_status_code, 0);
  EXPECT_EQ(red.status_code, 0);
  EXPECT_FALSE(orange.code_mat.empty());
  EXPECT_FALSE(red.code_mat.empty());
}

TEST(TopFaceDetectorTest, RejectsCoarseContourTouchingImageBoundary) {
  const TargetDetector detector(TestVisionConfig());
  cv::Mat binary_mask = cv::Mat::zeros(200, 280, CV_8UC1);
  cv::rectangle(binary_mask, cv::Rect(250, 30, 30, 130),
                cv::Scalar::all(255), cv::FILLED);

  const auto targets = detector.Detect(binary_mask, nullptr);

  EXPECT_EQ(TargetCount(targets), 0U);
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
