#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include "letbe/dataset_frame_buffer.h"

namespace letbe {
namespace {

TEST(DatasetFrameBufferTest, SaveAlwaysClonesCleanRawFrame) {
  DatasetFrameBuffer buffer;
  const cv::Mat raw(4, 5, CV_8UC3, cv::Scalar(11, 11, 11));
  const cv::Mat annotated(4, 5, CV_8UC3, cv::Scalar(222, 222, 222));
  buffer.UpdateRaw(raw, 7, 12.5);
  buffer.UpdateVision(annotated, 7);

  DatasetFrameSnapshot saved;
  ASSERT_TRUE(buffer.CloneRawForSave(&saved));
  EXPECT_EQ(saved.generation, 7U);
  EXPECT_DOUBLE_EQ(saved.received_at_sec, 12.5);
  EXPECT_EQ(cv::countNonZero(saved.image.reshape(1) != 11), 0);

  saved.image.setTo(cv::Scalar(99, 99, 99));
  DatasetFrameSnapshot saved_again;
  ASSERT_TRUE(buffer.CloneRawForSave(&saved_again));
  EXPECT_EQ(cv::countNonZero(saved_again.image.reshape(1) != 11), 0);
}

TEST(DatasetFrameBufferTest, RawAndVisionPreviewsRemainIndependent) {
  DatasetFrameBuffer buffer;
  cv::Mat raw(2, 3, CV_8UC3, cv::Scalar(11, 11, 11));
  cv::Mat annotated(2, 3, CV_8UC3, cv::Scalar(222, 222, 222));
  buffer.UpdateRaw(raw, 2, 3.0);
  buffer.UpdateVision(annotated, 2);

  raw.setTo(cv::Scalar(1, 1, 1));
  annotated.setTo(cv::Scalar(2, 2, 2));

  cv::Mat raw_preview;
  cv::Mat vision_preview;
  ASSERT_TRUE(buffer.CloneRawPreview(&raw_preview));
  ASSERT_TRUE(buffer.CloneVisionPreview(&vision_preview));
  EXPECT_EQ(cv::countNonZero(raw_preview.reshape(1) != 11), 0);
  EXPECT_EQ(cv::countNonZero(vision_preview.reshape(1) != 222), 0);
}

TEST(DatasetFrameBufferTest, EmptyAndNullOutputsFailWithoutCrashing) {
  DatasetFrameBuffer buffer;
  DatasetFrameSnapshot snapshot;
  cv::Mat preview;

  EXPECT_FALSE(buffer.CloneRawForSave(&snapshot));
  EXPECT_FALSE(buffer.CloneRawPreview(&preview));
  EXPECT_FALSE(buffer.CloneVisionPreview(&preview));
  EXPECT_FALSE(buffer.CloneRawForSave(nullptr));
  EXPECT_FALSE(buffer.CloneRawPreview(nullptr));
  EXPECT_FALSE(buffer.CloneVisionPreview(nullptr));
}

TEST(DatasetFrameBufferTest, EmptyUpdatesDoNotReplaceLastGoodImages) {
  DatasetFrameBuffer buffer;
  buffer.UpdateRaw(cv::Mat(1, 1, CV_8UC1, cv::Scalar(11)), 4, 8.0);
  buffer.UpdateVision(cv::Mat(1, 1, CV_8UC1, cv::Scalar(222)), 4);

  buffer.UpdateRaw(cv::Mat(), 5, 9.0);
  buffer.UpdateVision(cv::Mat(), 5);

  DatasetFrameSnapshot snapshot;
  cv::Mat vision;
  ASSERT_TRUE(buffer.CloneRawForSave(&snapshot));
  ASSERT_TRUE(buffer.CloneVisionPreview(&vision));
  EXPECT_EQ(snapshot.generation, 4U);
  EXPECT_EQ(snapshot.image.at<unsigned char>(0, 0), 11);
  EXPECT_EQ(vision.at<unsigned char>(0, 0), 222);
}

TEST(DatasetFrameBufferTest, KeepsLatestCompletedVisionWhileRawFramesAdvance) {
  DatasetFrameBuffer buffer;
  buffer.UpdateRaw(cv::Mat(1, 1, CV_8UC1, cv::Scalar(11)), 10, 3.0);
  buffer.UpdateRaw(cv::Mat(1, 1, CV_8UC1, cv::Scalar(12)), 11, 4.0);
  buffer.UpdateVision(cv::Mat(1, 1, CV_8UC1, cv::Scalar(222)), 10);

  cv::Mat vision;
  ASSERT_TRUE(buffer.CloneVisionPreview(&vision));
  EXPECT_EQ(vision.at<unsigned char>(0, 0), 222);

  buffer.UpdateVision(cv::Mat(1, 1, CV_8UC1, cv::Scalar(99)), 9);
  ASSERT_TRUE(buffer.CloneVisionPreview(&vision));
  EXPECT_EQ(vision.at<unsigned char>(0, 0), 222);

  buffer.UpdateVision(cv::Mat(1, 1, CV_8UC1, cv::Scalar(100)), 12);
  ASSERT_TRUE(buffer.CloneVisionPreview(&vision));
  EXPECT_EQ(vision.at<unsigned char>(0, 0), 222);
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
