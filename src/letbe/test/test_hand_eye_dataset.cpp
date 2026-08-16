#include <gtest/gtest.h>

#include <cstdio>
#include <string>

#include "letbe/hand_eye_dataset.h"
#include "letbe/robotics_calibration_types.h"

namespace letbe {
namespace robotics_calibration {
namespace {

HandEyeSample MakeSample(int id, double tx, double ty, double tz) {
  HandEyeSample sample;
  sample.sample_id = id;
  sample.timestamp_sec = 10.0 * id;
  sample.image_path = "img.png";
  sample.debug_image_path = "dbg.png";
  sample.camera_info.K = (cv::Mat_<double>(3, 3) << 900, 0, 640, 0, 900, 360,
                          0, 0, 1);
  sample.base_T_flange = PoseFromRotationTranslation(
      RotationFromRpy(0.1, -0.2, 0.3),
      (cv::Mat_<double>(3, 1) << tx, ty, tz));
  sample.camera_T_grid = PoseFromRotationTranslation(
      RotationFromRpy(-0.05, 0.15, 0.0),
      (cv::Mat_<double>(3, 1) << 1.0, 2.0, 3.0));
  sample.detected_points = 28;
  sample.reprojection_error_px = 0.2;
  return sample;
}

TEST(HandEyeDatasetTest, AppendAssignsSequentialIds) {
  HandEyeDataset dataset;
  EXPECT_EQ(AppendSample(&dataset, MakeSample(0, 1, 2, 3)), 1);
  EXPECT_EQ(AppendSample(&dataset, MakeSample(0, 4, 5, 6)), 2);
  ASSERT_EQ(dataset.samples.size(), 2u);
  EXPECT_EQ(dataset.samples[0].sample_id, 1);
  EXPECT_EQ(dataset.samples[1].sample_id, 2);
}

TEST(HandEyeDatasetTest, SaveAndLoadRoundTrip) {
  HandEyeDataset dataset;
  AppendSample(&dataset, MakeSample(0, 1, 2, 3));
  AppendSample(&dataset, MakeSample(0, 4, 5, 6));
  const std::string path = "/tmp/letbe_hand_eye_test.json";

  std::string error;
  ASSERT_TRUE(SaveHandEyeDataset(path, dataset, &error)) << error;

  HandEyeDataset loaded;
  ASSERT_TRUE(LoadHandEyeDataset(path, &loaded, &error)) << error;
  ASSERT_EQ(loaded.samples.size(), dataset.samples.size());
  for (size_t i = 0; i < loaded.samples.size(); ++i) {
    EXPECT_EQ(loaded.samples[i].sample_id, dataset.samples[i].sample_id);
    EXPECT_NEAR(loaded.samples[i].camera_info.K.at<double>(0, 0), 900.0, 1e-9);
    EXPECT_NEAR(loaded.samples[i].base_T_flange.at<double>(0, 3),
                dataset.samples[i].base_T_flange.at<double>(0, 3), 1e-9);
    EXPECT_NEAR(loaded.samples[i].camera_T_grid.at<double>(1, 3),
                dataset.samples[i].camera_T_grid.at<double>(1, 3), 1e-9);
    EXPECT_EQ(loaded.samples[i].detected_points, 28);
    EXPECT_NEAR(loaded.samples[i].reprojection_error_px, 0.2, 1e-9);
  }
  std::remove(path.c_str());
}

TEST(HandEyeDatasetTest, LoadMissingFileFails) {
  HandEyeDataset dataset;
  std::string error;
  EXPECT_FALSE(LoadHandEyeDataset("/tmp/definitely_missing.json", &dataset,
                                  &error));
  EXPECT_FALSE(error.empty());
}

}  // namespace
}  // namespace robotics_calibration
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
