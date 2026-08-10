#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "letbe/wrist_branch_continuity.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

double Deg(double value) { return value * kPi / 180.0; }

letbe::Joint6 CapturedPrevious() {
  return {Deg(39.86), Deg(9.10), Deg(-25.10),
          Deg(0.85), Deg(16.02), Deg(91.88)};
}

letbe::Joint6 CapturedRawFlip() {
  return {Deg(40.09), Deg(30.69), Deg(-58.62),
          Deg(-178.99), Deg(-27.90), Deg(-88.64)};
}

letbe::Joint6 CapturedContinuous() {
  return {Deg(39.91), Deg(12.31), Deg(-25.52),
          Deg(1.00), Deg(13.23), Deg(91.75)};
}

letbe::Pose6 CapturedTarget() {
  return {263.520, 217.880, 122.548, 3.140, 0.0, -0.920};
}

TEST(WristBranchContinuityTest,
     RecoversCapturedFlipWithControllerIkThenFkProof) {
  const letbe::Joint6 previous = CapturedPrevious();
  const letbe::Joint6 raw = CapturedRawFlip();
  const letbe::Pose6 target = CapturedTarget();
  int retry_calls = 0;
  int fk_calls = 0;

  const auto result = letbe::ResolveContinuousWristBranch(
      previous, raw, target, Deg(120.0), 10,
      [&] {
        ++retry_calls;
        return letbe::InverseJointCheck{
            true, CapturedContinuous(), "controller IK solved"};
      },
      [&](const letbe::Joint6& joints) {
        ++fk_calls;
        EXPECT_EQ(CapturedContinuous(), joints);
        return letbe::ForwardPoseCheck{true, target,
                                       "controller FK matched"};
      });

  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_TRUE(result.repaired);
  EXPECT_EQ(1, retry_calls);
  EXPECT_EQ(1, fk_calls);
  EXPECT_EQ(CapturedContinuous(), result.joints);
}

TEST(WristBranchContinuityTest,
     KeepsNormalBranchWithoutCallingRetryOrFk) {
  const letbe::Joint6 previous{};
  const letbe::Joint6 raw{Deg(1), Deg(2), Deg(3),
                          Deg(5), Deg(4), Deg(6)};
  int retry_calls = 0;
  int fk_calls = 0;

  const auto result = letbe::ResolveContinuousWristBranch(
      previous, raw, letbe::Pose6{}, Deg(120.0), 10,
      [&] {
        ++retry_calls;
        return letbe::InverseJointCheck{};
      },
      [&](const letbe::Joint6&) {
        ++fk_calls;
        return letbe::ForwardPoseCheck{};
      });

  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_FALSE(result.repaired);
  EXPECT_EQ(raw, result.joints);
  EXPECT_EQ(0, retry_calls);
  EXPECT_EQ(0, fk_calls);
}

TEST(WristBranchContinuityTest, OneAttemptRejectsExactUnsafeJoint) {
  letbe::Joint6 raw{};
  raw[1] = Deg(121.0);
  raw[3] = Deg(5.0);
  int retry_calls = 0;
  int fk_calls = 0;

  const auto result = letbe::ResolveContinuousWristBranch(
      letbe::Joint6{}, raw, letbe::Pose6{}, Deg(120.0), 1,
      [&] {
        ++retry_calls;
        return letbe::InverseJointCheck{};
      },
      [&](const letbe::Joint6&) {
        ++fk_calls;
        return letbe::ForwardPoseCheck{};
      });

  EXPECT_FALSE(result.ok);
  EXPECT_NE(std::string::npos, result.reason.find("J2"));
  EXPECT_EQ(0, retry_calls);
  EXPECT_EQ(0, fk_calls);
}

TEST(WristBranchContinuityTest, RejectsRetriedBranchWhenFkFails) {
  const auto result = letbe::ResolveContinuousWristBranch(
      CapturedPrevious(), CapturedRawFlip(), CapturedTarget(), Deg(120.0),
      10,
      [] {
        return letbe::InverseJointCheck{
            true, CapturedContinuous(), "controller IK solved"};
      },
      [](const letbe::Joint6&) {
        return letbe::ForwardPoseCheck{false, letbe::Pose6{},
                                       "FK transport failure"};
      });

  EXPECT_FALSE(result.ok);
  EXPECT_NE(std::string::npos, result.reason.find("FK transport failure"));
}

TEST(WristBranchContinuityTest, RejectsRetriedBranchBeyondPositionTolerance) {
  letbe::Pose6 wrong = CapturedTarget();
  wrong[0] += 0.51;
  const auto result = letbe::ResolveContinuousWristBranch(
      CapturedPrevious(), CapturedRawFlip(), CapturedTarget(), Deg(120.0),
      10,
      [] {
        return letbe::InverseJointCheck{
            true, CapturedContinuous(), "controller IK solved"};
      },
      [wrong](const letbe::Joint6&) {
        return letbe::ForwardPoseCheck{true, wrong, "FK solved"};
      });

  EXPECT_FALSE(result.ok);
  EXPECT_GT(result.max_position_error_mm, 0.5);
}

TEST(WristBranchContinuityTest,
     RejectsRetriedBranchBeyondWrappedOrientationTolerance) {
  letbe::Pose6 wrong = CapturedTarget();
  wrong[5] += Deg(0.51);
  const auto result = letbe::ResolveContinuousWristBranch(
      CapturedPrevious(), CapturedRawFlip(), CapturedTarget(), Deg(120.0),
      10,
      [] {
        return letbe::InverseJointCheck{
            true, CapturedContinuous(), "controller IK solved"};
      },
      [wrong](const letbe::Joint6&) {
        return letbe::ForwardPoseCheck{true, wrong, "FK solved"};
      });

  EXPECT_FALSE(result.ok);
  EXPECT_GT(result.max_orientation_error_rad, Deg(0.5));
}

TEST(WristBranchContinuityTest, RejectsRetryWhoseJ2StillJumps) {
  letbe::Joint6 retried = CapturedContinuous();
  retried[1] = CapturedPrevious()[1] + Deg(121.0);
  int retry_calls = 0;
  int fk_calls = 0;
  const auto result = letbe::ResolveContinuousWristBranch(
      CapturedPrevious(), CapturedRawFlip(), CapturedTarget(), Deg(120.0),
      2,
      [&] {
        ++retry_calls;
        return letbe::InverseJointCheck{true, retried,
                                        "controller IK solved"};
      },
      [&](const letbe::Joint6&) {
        ++fk_calls;
        return letbe::ForwardPoseCheck{true, CapturedTarget(), "FK solved"};
      });

  EXPECT_FALSE(result.ok);
  EXPECT_NE(std::string::npos, result.reason.find("J2"));
  EXPECT_EQ(1, retry_calls);
  EXPECT_EQ(0, fk_calls);
}

TEST(WristBranchContinuityTest, RecoversAfterThreeConsecutiveBadRetries) {
  int retry_calls = 0;
  const auto result = letbe::ResolveContinuousWristBranch(
      CapturedPrevious(), CapturedRawFlip(), CapturedTarget(), Deg(120.0),
      5,
      [&] {
        ++retry_calls;
        if (retry_calls <= 3) {
          return letbe::InverseJointCheck{
              true, CapturedRawFlip(), "still on flipped branch"};
        }
        return letbe::InverseJointCheck{
            true, CapturedContinuous(), "continuous branch"};
      },
      [](const letbe::Joint6&) {
        return letbe::ForwardPoseCheck{
            true, CapturedTarget(), "controller FK matched"};
      });

  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_EQ(4, retry_calls);
  EXPECT_TRUE(result.repaired);
}

TEST(WristBranchContinuityTest, StopsAtConfiguredAttemptLimit) {
  int retry_calls = 0;
  const auto result = letbe::ResolveContinuousWristBranch(
      CapturedPrevious(), CapturedRawFlip(), CapturedTarget(), Deg(120.0),
      4,
      [&] {
        ++retry_calls;
        return letbe::InverseJointCheck{
            true, CapturedRawFlip(), "still on flipped branch"};
      },
      [](const letbe::Joint6&) { return letbe::ForwardPoseCheck{}; });

  EXPECT_FALSE(result.ok);
  EXPECT_EQ(3, retry_calls);
  EXPECT_NE(std::string::npos, result.reason.find("J4"));
  EXPECT_NE(std::string::npos, result.reason.find("4 attempts"));
}

TEST(WristBranchContinuityTest,
     SkipsContinuousRetryOutsideJ6BoundaryAndFindsSafeRetry) {
  letbe::Joint6 previous{};
  previous[5] = Deg(32.0);
  letbe::Joint6 raw{};
  raw[3] = Deg(-179.0);
  raw[5] = Deg(2.0);

  letbe::Joint6 unsafe_retry{};
  unsafe_retry[5] = Deg(-176.5);  // unwraps near 32deg to 183.5deg
  letbe::Joint6 safe_retry{};
  safe_retry[5] = Deg(3.0);
  const std::vector<letbe::Joint6> retries{unsafe_retry, safe_retry};
  int retry_calls = 0;
  int fk_calls = 0;

  const auto result = letbe::ResolveContinuousWristBranch(
      previous, raw, letbe::Pose6{}, Deg(120.0), 3,
      [&] {
        const auto joints = retries.at(static_cast<std::size_t>(retry_calls));
        ++retry_calls;
        return letbe::InverseJointCheck{true, joints, "controller IK solved"};
      },
      [&](const letbe::Joint6& joints) {
        ++fk_calls;
        EXPECT_NEAR(Deg(3.0), joints[5], 1e-12);
        return letbe::ForwardPoseCheck{true, letbe::Pose6{}, "FK matched"};
      },
      [](const letbe::Joint6& joints, std::string* reason) {
        if (std::abs(joints[5]) < Deg(180.0)) {
          return true;
        }
        if (reason != nullptr) {
          *reason = "J6 candidate reaches hard boundary";
        }
        return false;
      });

  EXPECT_TRUE(result.ok) << result.reason;
  EXPECT_TRUE(result.repaired);
  EXPECT_EQ(2, retry_calls);
  EXPECT_EQ(1, fk_calls);
  EXPECT_NEAR(Deg(3.0), result.joints[5], 1e-12);
}

TEST(WristBranchContinuityTest,
     ExhaustsRetriesWhenEveryContinuousBranchViolatesJ6Boundary) {
  letbe::Joint6 previous{};
  previous[5] = Deg(32.0);
  letbe::Joint6 raw{};
  raw[3] = Deg(-179.0);
  raw[5] = Deg(2.0);
  letbe::Joint6 unsafe_retry{};
  unsafe_retry[5] = Deg(-176.5);
  int retry_calls = 0;
  int fk_calls = 0;

  const auto result = letbe::ResolveContinuousWristBranch(
      previous, raw, letbe::Pose6{}, Deg(120.0), 3,
      [&] {
        ++retry_calls;
        return letbe::InverseJointCheck{true, unsafe_retry,
                                        "controller IK solved"};
      },
      [&](const letbe::Joint6&) {
        ++fk_calls;
        return letbe::ForwardPoseCheck{true, letbe::Pose6{}, "FK matched"};
      },
      [](const letbe::Joint6& joints, std::string* reason) {
        if (std::abs(joints[5]) < Deg(180.0)) {
          return true;
        }
        if (reason != nullptr) {
          *reason = "J6 candidate reaches hard boundary";
        }
        return false;
      });

  EXPECT_FALSE(result.ok);
  EXPECT_EQ(2, retry_calls);
  EXPECT_EQ(0, fk_calls);
  EXPECT_NE(std::string::npos, result.reason.find("hard boundary"));
  EXPECT_NE(std::string::npos, result.reason.find("3 attempts"));
}

TEST(WristBranchContinuityTest,
     RejectsNonFiniteInputBeforeCallingRetryOrFk) {
  letbe::Joint6 raw = CapturedRawFlip();
  raw[5] = std::numeric_limits<double>::quiet_NaN();
  int retry_calls = 0;
  int fk_calls = 0;
  const auto result = letbe::ResolveContinuousWristBranch(
      CapturedPrevious(), raw, CapturedTarget(), Deg(120.0), 10,
      [&] {
        ++retry_calls;
        return letbe::InverseJointCheck{};
      },
      [&](const letbe::Joint6&) {
        ++fk_calls;
        return letbe::ForwardPoseCheck{};
      });

  EXPECT_FALSE(result.ok);
  EXPECT_NE(std::string::npos, result.reason.find("finite"));
  EXPECT_EQ(0, retry_calls);
  EXPECT_EQ(0, fk_calls);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
