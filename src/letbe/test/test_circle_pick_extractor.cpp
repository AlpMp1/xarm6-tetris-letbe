#include <gtest/gtest.h>

#include <optional>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "letbe/circle_pick_extractor.h"

namespace {

using letbe::calibration::CirclePickExtractionResult;
using letbe::calibration::ExtractCirclePickPoint;
using letbe::calibration::NextCalibrationLabel;

cv::Mat MakeThreeHoleImage() {
  cv::Mat image(360, 760, CV_8UC3, cv::Scalar(235, 235, 235));
  cv::rectangle(image, cv::Rect(80, 70, 600, 220),
                cv::Scalar(180, 185, 180), cv::FILLED);
  for (const cv::Point& center :
       {cv::Point(220, 180), cv::Point(320, 180), cv::Point(420, 180)}) {
    cv::circle(image, center, 6, cv::Scalar::all(15), cv::FILLED,
               cv::LINE_AA);
  }
  return image;
}

std::vector<cv::Mat> MakeFrames(int count) {
  std::vector<cv::Mat> frames;
  frames.reserve(static_cast<std::size_t>(count));
  for (int i = 0; i < count; ++i) {
    frames.push_back(MakeThreeHoleImage());
  }
  return frames;
}

TEST(CirclePickExtractorTest, ReturnsOneFusedMiddlePointAndNextLabel) {
  const CirclePickExtractionResult result =
      ExtractCirclePickPoint(MakeFrames(15), "p01");

  ASSERT_TRUE(result.ok) << result.status;
  EXPECT_EQ(result.label, "p01");
  EXPECT_EQ(result.next_label, "p02");
  EXPECT_NEAR(result.center.x, 320.0, 0.5);
  EXPECT_NEAR(result.center.y, 180.0, 0.5);
  EXPECT_EQ(result.valid_frames, 15);
  EXPECT_FALSE(result.representative_frame.empty());
  EXPECT_FALSE(result.debug_image.empty());
  EXPECT_FALSE(result.mask.empty());
}

TEST(CirclePickExtractorTest, PreservesLabelWidthAcrossCarry) {
  EXPECT_EQ(NextCalibrationLabel("p09"),
            std::optional<std::string>("p10"));
  EXPECT_EQ(NextCalibrationLabel("c009"),
            std::optional<std::string>("c010"));
  EXPECT_EQ(NextCalibrationLabel("point99"),
            std::optional<std::string>("point100"));
  EXPECT_FALSE(NextCalibrationLabel("p").has_value());
  EXPECT_FALSE(NextCalibrationLabel("p00").has_value());
}

TEST(CirclePickExtractorTest, RejectsWrongFrameCountWithoutPoint) {
  const CirclePickExtractionResult result =
      ExtractCirclePickPoint(MakeFrames(14), "p01");

  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, "WRONG_FRAME_COUNT");
  EXPECT_TRUE(result.representative_frame.empty());
  EXPECT_TRUE(result.debug_image.empty());
  EXPECT_TRUE(result.mask.empty());
}

TEST(CirclePickExtractorTest, RejectsInvalidLabelWithoutPoint) {
  const CirclePickExtractionResult result =
      ExtractCirclePickPoint(MakeFrames(15), "invalid");

  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, "INVALID_LABEL");
  EXPECT_TRUE(result.debug_image.empty());
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
