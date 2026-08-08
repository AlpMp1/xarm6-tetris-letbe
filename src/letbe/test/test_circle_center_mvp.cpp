#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "letbe/circle_center_mvp.h"

namespace {

using letbe::calibration::CircleBatchResult;
using letbe::calibration::CircleFrameResult;
using letbe::calibration::DetectCircleCenter;
using letbe::calibration::DrawCircleCenterResult;
using letbe::calibration::FuseCircleCenters;

cv::Mat MakeImage(const std::vector<cv::Point>& centers) {
  cv::Mat image(360, 760, CV_8UC3, cv::Scalar(235, 235, 235));
  cv::rectangle(image, cv::Rect(80, 70, 600, 220),
                cv::Scalar(180, 185, 180), cv::FILLED);
  for (const cv::Point& center : centers) {
    cv::circle(image, center, 6, cv::Scalar::all(15), cv::FILLED,
               cv::LINE_AA);
  }
  return image;
}

CircleFrameResult Measurement(double x, double y, bool ok = true) {
  CircleFrameResult result;
  result.ok = ok;
  result.status = ok ? "OK" : "NO_TRIPLET";
  result.center = cv::Point2d(x, y);
  result.midpoint_error_px = ok ? 0.2 : 99.0;
  return result;
}

TEST(CircleCenterMvpTest, SelectsMiddleOfUniqueTriplet) {
  cv::Mat image = MakeImage({{220, 180}, {320, 180}, {420, 180}, {600, 260}});
  const CircleFrameResult result = DetectCircleCenter(image);

  ASSERT_TRUE(result.ok) << result.status;
  EXPECT_NEAR(result.center.x, 320.0, 0.5);
  EXPECT_NEAR(result.center.y, 180.0, 0.5);
  EXPECT_LE(result.midpoint_error_px, 1.0);
}

TEST(CircleCenterMvpTest, RejectsTwoHoles) {
  const CircleFrameResult result =
      DetectCircleCenter(MakeImage({{220, 180}, {320, 180}}));
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, "NO_TRIPLET");
}

TEST(CircleCenterMvpTest, RejectsTwoEquallyValidTriplets) {
  const CircleFrameResult result = DetectCircleCenter(MakeImage(
      {{160, 120}, {260, 120}, {360, 120},
       {400, 240}, {500, 240}, {600, 240}}));
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, "AMBIGUOUS_TRIPLET");
}

TEST(CircleCenterMvpTest, FusesFifteenFramesAndRejectsOneOutlier) {
  std::vector<CircleFrameResult> frames;
  for (int i = 0; i < 14; ++i) {
    frames.push_back(Measurement(320.2 + 0.06 * ((i % 3) - 1),
                                 180.1 + 0.05 * ((i % 2) ? 1 : -1)));
  }
  frames.push_back(Measurement(324.2, 180.1));

  const CircleBatchResult result = FuseCircleCenters(frames);

  ASSERT_TRUE(result.ok) << result.status;
  EXPECT_EQ(result.valid_frames, 14);
  EXPECT_NEAR(result.center.x, 320.2, 0.1);
  EXPECT_NEAR(result.center.y, 180.1, 0.1);
  EXPECT_LE(result.center_mad_px, 0.35);
}

TEST(CircleCenterMvpTest, RejectsFewerThanTwelveValidFrames) {
  std::vector<CircleFrameResult> frames;
  for (int i = 0; i < 11; ++i) {
    frames.push_back(Measurement(320.0, 180.0));
  }
  for (int i = 0; i < 4; ++i) {
    frames.push_back(Measurement(0.0, 0.0, false));
  }

  const CircleBatchResult result = FuseCircleCenters(frames);

  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, "INSUFFICIENT_VALID_FRAMES");
}

TEST(CircleCenterMvpTest, DrawsOnlyTinyRedCenterPoint) {
  const cv::Mat image = MakeImage({{220, 180}, {320, 180}, {420, 180}});
  const CircleFrameResult frame = DetectCircleCenter(image);
  ASSERT_TRUE(frame.ok) << frame.status;
  CircleBatchResult batch;
  batch.ok = true;
  batch.status = "OK";
  batch.center = frame.center;

  const cv::Mat annotated = DrawCircleCenterResult(image, frame, batch);
  const cv::Point center(cvRound(batch.center.x), cvRound(batch.center.y));
  EXPECT_EQ(annotated.at<cv::Vec3b>(center), cv::Vec3b(0, 0, 255));
  EXPECT_NE(annotated.at<cv::Vec3b>(center + cv::Point(2, 0)),
            cv::Vec3b(0, 0, 255));
  EXPECT_NE(annotated.at<cv::Vec3b>(center + cv::Point(0, 2)),
            cv::Vec3b(0, 0, 255));
  EXPECT_NE(annotated.at<cv::Vec3b>(center + cv::Point(3, 0)),
            cv::Vec3b(0, 0, 255));
  EXPECT_NE(annotated.at<cv::Vec3b>(center + cv::Point(0, 3)),
            cv::Vec3b(0, 0, 255));
}

TEST(CircleCenterMvpTest, DrawsRedPointAtSubpixelCenter) {
  const cv::Mat image(100, 100, CV_8UC3, cv::Scalar(100, 100, 100));
  CircleFrameResult frame;
  frame.ok = true;
  for (int i = 0; i < 3; ++i) {
    frame.holes[static_cast<std::size_t>(i)] =
        cv::RotatedRect(cv::Point2f(10.0F + 10.0F * i, 10.0F),
                        cv::Size2f(4.0F, 4.0F), 0.0F);
  }
  CircleBatchResult batch;
  batch.ok = true;
  batch.center = cv::Point2d(50.25, 50.75);

  const cv::Mat annotated = DrawCircleCenterResult(image, frame, batch);
  cv::Point2d weighted_sum(0.0, 0.0);
  double total_weight = 0.0;
  for (int y = 0; y < annotated.rows; ++y) {
    for (int x = 0; x < annotated.cols; ++x) {
      const cv::Vec3b pixel = annotated.at<cv::Vec3b>(y, x);
      const double weight = std::max(
          0.0, static_cast<double>(pixel[2]) -
                   std::max<double>(pixel[0], pixel[1]));
      weighted_sum += cv::Point2d(x, y) * weight;
      total_weight += weight;
    }
  }

  ASSERT_GT(total_weight, 0.0);
  const cv::Point2d displayed_center =
      weighted_sum * (1.0 / total_weight);
  EXPECT_NEAR(displayed_center.x, batch.center.x, 0.08);
  EXPECT_NEAR(displayed_center.y, batch.center.y, 0.08);
}

TEST(CircleCenterMvpTest, OutputMaskContainsOnlySelectedTriplet) {
  const cv::Point clutter(600, 260);
  const CircleFrameResult result = DetectCircleCenter(
      MakeImage({{220, 180}, {320, 180}, {420, 180}, clutter}));

  ASSERT_TRUE(result.ok) << result.status;
  EXPECT_EQ(result.mask.at<unsigned char>(cv::Point(220, 180)), 255);
  EXPECT_EQ(result.mask.at<unsigned char>(cv::Point(320, 180)), 255);
  EXPECT_EQ(result.mask.at<unsigned char>(cv::Point(420, 180)), 255);
  EXPECT_EQ(result.mask.at<unsigned char>(clutter), 0);
}

TEST(CircleCenterMvpTest, DetectsCurrentRectifiedBoardImage) {
  const cv::Mat image = cv::imread(LETBE_CIRCLE_MVP_IMAGE);
  ASSERT_FALSE(image.empty());

  const CircleFrameResult result = DetectCircleCenter(image);

  ASSERT_TRUE(result.ok) << result.status;
  EXPECT_GT(result.center.x, 500.0);
  EXPECT_LT(result.center.x, 650.0);
  EXPECT_GT(result.center.y, 230.0);
  EXPECT_LT(result.center.y, 310.0);
  EXPECT_LE(result.midpoint_error_px, 1.0);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
