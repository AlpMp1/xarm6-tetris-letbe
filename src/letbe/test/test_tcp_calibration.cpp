#include <gtest/gtest.h>

#include <cmath>

#include "letbe/robotics_calibration_types.h"
#include "letbe/tcp_calibration.h"

namespace letbe {
namespace robotics_calibration {
namespace {

TEST(TcpCalibrationTest, RecoversKnownOffsetAndFixedPoint) {
  const cv::Mat flange_p_tcp =
      (cv::Mat_<double>(3, 1) << 15.0, -8.0, 45.0);
  const cv::Mat base_p_fixed =
      (cv::Mat_<double>(3, 1) << 320.0, 180.0, 120.0);

  const std::vector<Pose> poses =
      GenerateSyntheticTcpPoses(flange_p_tcp, base_p_fixed, 8);

  const TcpCalibrationResult result = SolveTcpCalibration(poses);
  ASSERT_TRUE(result.ok) << result.status;
  EXPECT_NEAR(result.flange_p_tcp.at<double>(0), 15.0, 1e-6);
  EXPECT_NEAR(result.flange_p_tcp.at<double>(1), -8.0, 1e-6);
  EXPECT_NEAR(result.flange_p_tcp.at<double>(2), 45.0, 1e-6);
  EXPECT_NEAR(result.base_p_fixed.at<double>(0), 320.0, 1e-6);
  EXPECT_NEAR(result.base_p_fixed.at<double>(1), 180.0, 1e-6);
  EXPECT_NEAR(result.base_p_fixed.at<double>(2), 120.0, 1e-6);
  EXPECT_LT(result.residual_mm, 1e-6);
}

TEST(TcpCalibrationTest, RejectsTooFewSamples) {
  const cv::Mat flange_p_tcp = (cv::Mat_<double>(3, 1) << 1, 2, 3);
  const cv::Mat base_p_fixed = (cv::Mat_<double>(3, 1) << 4, 5, 6);
  const std::vector<Pose> poses =
      GenerateSyntheticTcpPoses(flange_p_tcp, base_p_fixed, 3);
  const TcpCalibrationResult result = SolveTcpCalibration(poses);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, "INSUFFICIENT_SAMPLES");
}

}  // namespace
}  // namespace robotics_calibration
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
