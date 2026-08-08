#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include <opencv2/imgproc.hpp>

#include "letbe/top_face_refiner.h"

namespace letbe {
namespace {

cv::Scalar BgrFromHsv(unsigned char h, unsigned char s, unsigned char v) {
  cv::Mat hsv(1, 1, CV_8UC3, cv::Scalar(h, s, v));
  cv::Mat bgr;
  cv::cvtColor(hsv, bgr, cv::COLOR_HSV2BGR);
  const cv::Vec3b value = bgr.at<cv::Vec3b>(0, 0);
  return cv::Scalar(value[0], value[1], value[2]);
}

void PaintCandidate(const cv::Rect& rect, unsigned char h, unsigned char s,
                    unsigned char v, cv::Mat* image, cv::Mat* mask) {
  ASSERT_NE(image, nullptr);
  ASSERT_NE(mask, nullptr);
  (*image)(rect).setTo(BgrFromHsv(h, s, v));
  (*mask)(rect).setTo(cv::Scalar(255));
}

VisionConfig TestConfig() {
  VisionConfig config;
  config.top_face_refine.close_kernel = 1;
  config.top_face_refine.open_kernel = 1;
  config.top_face_refine.min_candidate_pixels = 100;
  config.top_face_refine.min_peak_pixels = 20;
  config.top_face_refine.min_peak_ratio = 0.01;
  return config;
}

double HueDistanceFromZero(double hue) {
  const double direct = std::abs(hue);
  return std::min(direct, 180.0 - direct);
}

TEST(TopFaceRefinerTest, RemovesBrightSideAndReturnsSquareTop) {
  cv::Mat image(160, 160, CV_8UC3, cv::Scalar::all(0));
  cv::Mat binary_mask = cv::Mat::zeros(image.size(), CV_8UC1);
  const cv::Rect top(50, 35, 60, 60);
  const cv::Rect side(50, 95, 60, 35);
  PaintCandidate(top, 60, 180, 120, &image, &binary_mask);
  PaintCandidate(side, 60, 180, 245, &image, &binary_mask);

  VisionConfig config = TestConfig();
  config.top_face_refine.close_kernel = 5;
  config.top_face_refine.open_kernel = 3;
  config.top_face_refine.square_area_ratio_min = 0.30;
  const cv::RotatedRect coarse_rect(cv::Point2f(80.0f, 80.0f),
                                    cv::Size2f(100.0f, 100.0f), 0.0f);

  const TopFaceRefinement result =
      TopFaceRefiner(config).Refine(image, binary_mask, coarse_rect,
                                    PieceColor::ORANGE);

  ASSERT_TRUE(result.success) << ToCString(result.failure_code) << ": "
                              << result.failure_detail;
  EXPECT_EQ(result.failure_code, TopFaceFailureCode::kNone);
  EXPECT_STREQ(ToCString(result.failure_code), "NONE");
  const cv::Point side_sample(80 - result.roi.x, 110 - result.roi.y);
  ASSERT_TRUE(cv::Rect(0, 0, result.refined_mask_roi.cols,
                       result.refined_mask_roi.rows)
                  .contains(side_sample));
  EXPECT_EQ(result.refined_mask_roi.at<unsigned char>(side_sample), 0);
  EXPECT_NEAR(result.refined_rect.center.x, 79.5, 1.0);
  EXPECT_NEAR(result.refined_rect.center.y, 64.5, 1.0);
  EXPECT_LT(std::abs(result.refined_rect.center.y - 64.5),
            std::abs(result.refined_rect.center.y - coarse_rect.center.y));
}

TEST(TopFaceRefinerTest, HandlesHueAcrossZeroAndOneSeventyNine) {
  cv::Mat image(140, 140, CV_8UC3, cv::Scalar::all(0));
  cv::Mat binary_mask = cv::Mat::zeros(image.size(), CV_8UC1);
  PaintCandidate(cv::Rect(40, 40, 30, 60), 178, 190, 120, &image,
                 &binary_mask);
  PaintCandidate(cv::Rect(70, 40, 30, 60), 2, 190, 120, &image,
                 &binary_mask);

  VisionConfig config = TestConfig();
  config.top_face_refine.square_area_ratio_min = 0.50;
  const cv::RotatedRect coarse_rect(cv::Point2f(70.0f, 70.0f),
                                    cv::Size2f(70.0f, 70.0f), 0.0f);

  const TopFaceRefinement result =
      TopFaceRefiner(config).Refine(image, binary_mask, coarse_rect,
                                    PieceColor::ORANGE);

  ASSERT_TRUE(result.success) << ToCString(result.failure_code) << ": "
                              << result.failure_detail;
  EXPECT_LT(HueDistanceFromZero(result.dominant_hsv[0]), 4.0);
  EXPECT_GT(result.final_mask_pixels, 3400);
}

TEST(TopFaceRefinerTest, RejectsTwoLargeDisconnectedComponents) {
  cv::Mat image(160, 160, CV_8UC3, cv::Scalar::all(0));
  cv::Mat binary_mask = cv::Mat::zeros(image.size(), CV_8UC1);
  PaintCandidate(cv::Rect(45, 50, 25, 30), 60, 180, 120, &image,
                 &binary_mask);
  PaintCandidate(cv::Rect(90, 50, 25, 30), 60, 180, 120, &image,
                 &binary_mask);

  VisionConfig config = TestConfig();
  config.top_face_refine.close_kernel = 1;
  config.top_face_refine.open_kernel = 1;
  const cv::RotatedRect coarse_rect(cv::Point2f(80.0f, 80.0f),
                                    cv::Size2f(100.0f, 100.0f), 0.0f);

  const TopFaceRefinement result =
      TopFaceRefiner(config).Refine(image, binary_mask, coarse_rect,
                                    PieceColor::ORANGE);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.failure_code, TopFaceFailureCode::kMultipleComponents);
  EXPECT_STREQ(ToCString(result.failure_code), "MULTIPLE_COMPONENTS");
  EXPECT_EQ(result.largest_component_pixels, result.second_component_pixels);
}

TEST(TopFaceRefinerTest, RejectsPeakWithTooFewPixels) {
  cv::Mat image(120, 120, CV_8UC3, cv::Scalar::all(0));
  cv::Mat binary_mask = cv::Mat::zeros(image.size(), CV_8UC1);
  PaintCandidate(cv::Rect(35, 35, 50, 50), 60, 180, 120, &image,
                 &binary_mask);

  VisionConfig config = TestConfig();
  config.top_face_refine.min_peak_pixels = 3000;
  const cv::RotatedRect coarse_rect(cv::Point2f(60.0f, 60.0f),
                                    cv::Size2f(60.0f, 60.0f), 0.0f);

  const TopFaceRefinement result =
      TopFaceRefiner(config).Refine(image, binary_mask, coarse_rect,
                                    PieceColor::ORANGE);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.failure_code, TopFaceFailureCode::kHsvPeakTooSmall);
  EXPECT_STREQ(ToCString(result.failure_code), "HSV_PEAK_TOO_SMALL");
  EXPECT_LT(result.peak_pixels, config.top_face_refine.min_peak_pixels);
}

TEST(TopFaceRefinerTest, UsesCodedGeometryProfile) {
  cv::Mat image(160, 160, CV_8UC3, cv::Scalar::all(0));
  cv::Mat binary_mask = cv::Mat::zeros(image.size(), CV_8UC1);
  PaintCandidate(cv::Rect(44, 55, 72, 48), 60, 180, 120, &image,
                 &binary_mask);

  VisionConfig config = TestConfig();
  // Coarse detection keeps its stricter ratio profile.  Top-face refinement
  // must use its own profile so a visually valid HSV mask is not rejected
  // merely because perspective nudges its minimum-area rectangle wider.
  config.coded_ratio_min = 1.60;
  config.coded_ratio_max = 1.70;
  config.top_face_refine.coded_shape_ratio_min = 1.40;
  config.top_face_refine.coded_shape_ratio_max = 1.60;
  config.square_ratio_min = 0.90;
  config.square_ratio_max = 1.10;
  config.line_ratio_min = 4.0;
  config.line_ratio_max = 5.0;
  config.top_face_refine.coded_area_ratio_min = 0.50;
  config.top_face_refine.coded_area_ratio_max = 0.80;
  const cv::RotatedRect coarse_rect(cv::Point2f(80.0f, 79.0f),
                                    cv::Size2f(90.0f, 60.0f), 0.0f);

  const TopFaceRefinement result =
      TopFaceRefiner(config).Refine(image, binary_mask, coarse_rect,
                                    PieceColor::GREEN);

  ASSERT_TRUE(result.success) << ToCString(result.failure_code) << ": "
                              << result.failure_detail;
  EXPECT_GT(result.shape_ratio,
            config.top_face_refine.coded_shape_ratio_min);
  EXPECT_LT(result.shape_ratio,
            config.top_face_refine.coded_shape_ratio_max);
}

TEST(TopFaceRefinerTest, AlignsCodedTopFaceRectToCoarseOrientation) {
  cv::Mat image(180, 180, CV_8UC3, cv::Scalar::all(0));
  cv::Mat binary_mask = cv::Mat::zeros(image.size(), CV_8UC1);
  PaintCandidate(cv::Rect(54, 66, 72, 48), 60, 180, 120, &image,
                 &binary_mask);

  VisionConfig config = TestConfig();
  config.top_face_refine.coded_area_ratio_min = 0.30;
  config.top_face_refine.coded_area_ratio_max = 1.10;
  config.top_face_refine.coded_shape_ratio_min = 1.0;
  config.top_face_refine.coded_shape_ratio_max = 2.0;
  const cv::RotatedRect coarse_rect(cv::Point2f(90.0f, 90.0f),
                                    cv::Size2f(90.0f, 60.0f), 30.0f);

  const TopFaceRefinement result =
      TopFaceRefiner(config).Refine(image, binary_mask, coarse_rect,
                                    PieceColor::GREEN);

  ASSERT_TRUE(result.success) << ToCString(result.failure_code) << ": "
                              << result.failure_detail;
  EXPECT_NEAR(result.refined_rect.angle, coarse_rect.angle, 1e-5);
  EXPECT_NEAR(result.refined_rect.center.x, coarse_rect.center.x, 1.0);
  EXPECT_NEAR(result.refined_rect.center.y, coarse_rect.center.y, 1.0);
}

TEST(TopFaceRefinerTest, UsesRedLineGeometryProfile) {
  cv::Mat image(160, 160, CV_8UC3, cv::Scalar::all(0));
  cv::Mat binary_mask = cv::Mat::zeros(image.size(), CV_8UC1);
  PaintCandidate(cv::Rect(30, 70, 100, 22), 0, 200, 120, &image,
                 &binary_mask);

  VisionConfig config = TestConfig();
  config.line_ratio_min = 4.40;
  config.line_ratio_max = 5.20;
  config.coded_ratio_min = 1.20;
  config.coded_ratio_max = 1.80;
  config.top_face_refine.line_area_ratio_min = 0.50;
  config.top_face_refine.line_area_ratio_max = 0.80;
  const cv::RotatedRect coarse_rect(cv::Point2f(80.0f, 81.0f),
                                    cv::Size2f(110.0f, 30.0f), 0.0f);

  const TopFaceRefinement result =
      TopFaceRefiner(config).Refine(image, binary_mask, coarse_rect,
                                    PieceColor::RED);

  ASSERT_TRUE(result.success) << ToCString(result.failure_code) << ": "
                              << result.failure_detail;
  EXPECT_EQ(result.h_radius, config.top_face_refine.red_h_radius);
  EXPECT_GT(result.shape_ratio, config.line_ratio_min);
  EXPECT_LT(result.shape_ratio, config.line_ratio_max);
}

TEST(TopFaceRefinerTest, RejectsExcessiveCenterShift) {
  cv::Mat image(160, 160, CV_8UC3, cv::Scalar::all(0));
  cv::Mat binary_mask = cv::Mat::zeros(image.size(), CV_8UC1);
  PaintCandidate(cv::Rect(35, 35, 50, 50), 60, 180, 120, &image,
                 &binary_mask);

  VisionConfig config = TestConfig();
  config.top_face_refine.square_area_ratio_min = 0.20;
  config.top_face_refine.square_area_ratio_max = 0.40;
  config.top_face_refine.max_center_shift_short_side_ratio = 0.10;
  const cv::RotatedRect coarse_rect(cv::Point2f(80.0f, 80.0f),
                                    cv::Size2f(100.0f, 100.0f), 0.0f);

  const TopFaceRefinement result =
      TopFaceRefiner(config).Refine(image, binary_mask, coarse_rect,
                                    PieceColor::ORANGE);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.failure_code, TopFaceFailureCode::kCenterShiftInvalid);
  EXPECT_STREQ(ToCString(result.failure_code), "CENTER_SHIFT_INVALID");
  EXPECT_GT(result.center_shift_short_side_ratio,
            config.top_face_refine.max_center_shift_short_side_ratio);
}

TEST(TopFaceRefinerTest, RejectsCenterOutsideCoarseCandidateRegion) {
  cv::Mat image(160, 160, CV_8UC3, cv::Scalar::all(0));
  cv::Mat binary_mask = cv::Mat::zeros(image.size(), CV_8UC1);

  // The dominant coarse component is an L-shaped coded-piece silhouette. Its
  // dark top has been lost to the highlight cutoff, while a smaller disconnected
  // square inside the coarse rectangle still has valid HSV support.
  PaintCandidate(cv::Rect(30, 30, 100, 30), 60, 180, 245, &image,
                 &binary_mask);
  PaintCandidate(cv::Rect(30, 60, 30, 70), 60, 180, 245, &image,
                 &binary_mask);
  PaintCandidate(cv::Rect(83, 83, 30, 30), 60, 180, 120, &image,
                 &binary_mask);

  VisionConfig config = TestConfig();
  config.top_face_refine.square_area_ratio_min = 0.05;
  config.top_face_refine.square_area_ratio_max = 0.15;
  const cv::RotatedRect coarse_rect(cv::Point2f(80.0f, 80.0f),
                                    cv::Size2f(100.0f, 100.0f), 0.0f);

  const TopFaceRefinement result =
      TopFaceRefiner(config).Refine(image, binary_mask, coarse_rect,
                                    PieceColor::ORANGE);

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.failure_code, TopFaceFailureCode::kCenterShiftInvalid);
  EXPECT_STREQ(ToCString(result.failure_code), "CENTER_SHIFT_INVALID");
  EXPECT_GE(result.area_ratio,
            config.top_face_refine.square_area_ratio_min);
  EXPECT_LE(result.area_ratio,
            config.top_face_refine.square_area_ratio_max);
  EXPECT_GE(result.shape_ratio, config.square_ratio_min);
  EXPECT_LE(result.shape_ratio, config.square_ratio_max);
  EXPECT_LE(result.center_shift_short_side_ratio,
            config.top_face_refine.max_center_shift_short_side_ratio);
}

TEST(TopFaceRefinerTest, RejectsRoiClippedByImageBoundary) {
  cv::Mat image(100, 100, CV_8UC3, cv::Scalar::all(0));
  cv::Mat binary_mask = cv::Mat::zeros(image.size(), CV_8UC1);
  const cv::RotatedRect coarse_rect(cv::Point2f(15.0f, 50.0f),
                                    cv::Size2f(30.0f, 30.0f), 0.0f);

  const TopFaceRefinement result =
      TopFaceRefiner(TestConfig()).Refine(image, binary_mask, coarse_rect,
                                          PieceColor::ORANGE);

  EXPECT_TRUE(result.attempted);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.failure_code, TopFaceFailureCode::kRoiClipped);
  EXPECT_STREQ(ToCString(result.failure_code), "ROI_CLIPPED");
}

TEST(TopFaceRefinerTest, RejectsExtremeRoiExpansionAsInvalidInput) {
  cv::Mat image(100, 100, CV_8UC3, cv::Scalar::all(0));
  cv::Mat binary_mask = cv::Mat::zeros(image.size(), CV_8UC1);
  VisionConfig config = TestConfig();
  config.top_face_refine.roi_expand_px = std::numeric_limits<int>::max();
  const cv::RotatedRect coarse_rect(cv::Point2f(50.0f, 50.0f),
                                    cv::Size2f(30.0f, 30.0f), 0.0f);

  const TopFaceRefinement result =
      TopFaceRefiner(config).Refine(image, binary_mask, coarse_rect,
                                    PieceColor::ORANGE);

  EXPECT_TRUE(result.attempted);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.failure_code, TopFaceFailureCode::kInvalidInput);
  EXPECT_STREQ(ToCString(result.failure_code), "INVALID_INPUT");
  EXPECT_NE(result.failure_detail.find("roi_expand_px"), std::string::npos);
}

TEST(TopFaceRefinerTest, RejectsExpandedRoiWhoseRightEndpointExceedsIntRange) {
  cv::Mat image(100, 100, CV_8UC3, cv::Scalar::all(0));
  cv::Mat binary_mask = cv::Mat::zeros(image.size(), CV_8UC1);
  VisionConfig config = TestConfig();
  config.top_face_refine.roi_expand_px = kMaxTopFaceRoiExpandPx;

  // This value is representable by float/OpenCV boundingRect. The expanded
  // x and width each still fit int, but their right endpoint does not.
  const cv::RotatedRect coarse_rect(cv::Point2f(2147480000.0f, 50.0f),
                                    cv::Size2f(100.0f, 30.0f), 0.0f);

  const TopFaceRefinement result =
      TopFaceRefiner(config).Refine(image, binary_mask, coarse_rect,
                                    PieceColor::ORANGE);

  EXPECT_TRUE(result.attempted);
  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.failure_code, TopFaceFailureCode::kInvalidInput);
  EXPECT_STREQ(ToCString(result.failure_code), "INVALID_INPUT");
  EXPECT_NE(result.failure_detail.find("geometry limits"), std::string::npos);
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
