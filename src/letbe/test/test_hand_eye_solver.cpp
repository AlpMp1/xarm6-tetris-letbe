#include <gtest/gtest.h>

#include <cmath>

#include "letbe/hand_eye_solver.h"
#include "letbe/robotics_calibration_types.h"

namespace letbe {
namespace robotics_calibration {
namespace {

double RotationErrorRad(const cv::Mat& a, const cv::Mat& b) {
  // Angular distance between two rotation matrices.
  const cv::Mat rel = a.t() * b;
  const double trace = cv::trace(rel)[0];
  const double cos_theta = std::max(-1.0, std::min(1.0, (trace - 1.0) / 2.0));
  return std::acos(cos_theta);
}

TEST(HandEyeSolverTest, RecoversKnownFlangeToCameraOnSyntheticData) {
  const int sample_count = 20;
  const SyntheticHandEyeData data =
      GenerateSyntheticHandEyeData(sample_count, 420.0);

  const HandEyeResult result =
      SolveHandEye(data.base_T_flange, data.camera_T_grid,
                   cv::CALIB_HAND_EYE_TSAI);
  ASSERT_TRUE(result.ok) << result.status;

  const double translation_error =
      cv::norm(TranslationPart(result.flange_T_camera) -
               TranslationPart(data.flange_T_camera));
  const double rotation_error =
      RotationErrorRad(RotationPart(result.flange_T_camera),
                       RotationPart(data.flange_T_camera));
  EXPECT_LT(translation_error, 1e-3);
  EXPECT_LT(rotation_error, 1e-3);
}

TEST(HandEyeSolverTest, RejectsMismatchedSampleCounts) {
  const std::vector<Pose> one = {MakeIdentityPose()};
  const std::vector<Pose> two = {MakeIdentityPose(), MakeIdentityPose()};
  const HandEyeResult result = SolveHandEye(one, two);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, "SAMPLE_COUNT");
}

TEST(HandEyeSolverTest, SyntheticDataComposesSelfConsistently) {
  // Verify the generated C_T_G is exactly consistent with B_T_G, B_T_F, F_T_C.
  const SyntheticHandEyeData data = GenerateSyntheticHandEyeData(5, 400.0);
  for (size_t i = 0; i < data.base_T_flange.size(); ++i) {
    const Pose reconstructed = ComposePose(
        data.base_T_flange[i],
        ComposePose(data.flange_T_camera, data.camera_T_grid[i]));
    // reconstructed = B_T_F * F_T_C * C_T_G should equal B_T_G.
    const double translation_error =
        cv::norm(TranslationPart(reconstructed) -
                 TranslationPart(data.base_T_grid));
    EXPECT_LT(translation_error, 1e-6);
  }
}

}  // namespace
}  // namespace robotics_calibration
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
