#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "letbe/calibration_fit.h"

namespace {

using letbe::calibration::FitPlanar;
using letbe::calibration::FitBestPlanar;
using letbe::calibration::FlattenCoefficients;
using letbe::calibration::PlanarModel;
using letbe::calibration::PlanarPair;

TEST(CalibrationFitTest, FitsAffineFromThreeOrMorePairs) {
  std::vector<PlanarPair> pairs;
  const std::vector<cv::Point2d> sources = {
      {0.0, 0.0}, {2.0, 0.0}, {0.0, 3.0}, {4.0, 5.0}, {-2.0, 1.0}};
  for (std::size_t i = 0; i < sources.size(); ++i) {
    const cv::Point2d source = sources[i];
    const cv::Point2d target(2.0 * source.x + 3.0 * source.y + 5.0,
                             -1.0 * source.x + 4.0 * source.y - 2.0);
    pairs.push_back(PlanarPair{"p" + std::to_string(i + 1), source, target});
  }

  letbe::calibration::FitReport report;
  std::string error;
  ASSERT_TRUE(FitPlanar(PlanarModel::kAffine, pairs, &report, &error)) << error;

  const std::vector<double> coeffs = FlattenCoefficients(report);
  ASSERT_EQ(coeffs.size(), 6u);
  EXPECT_NEAR(coeffs[0], 2.0, 1e-6);
  EXPECT_NEAR(coeffs[1], 3.0, 1e-6);
  EXPECT_NEAR(coeffs[2], 5.0, 1e-6);
  EXPECT_NEAR(coeffs[3], -1.0, 1e-6);
  EXPECT_NEAR(coeffs[4], 4.0, 1e-6);
  EXPECT_NEAR(coeffs[5], -2.0, 1e-6);
  EXPECT_NEAR(report.training_rms, 0.0, 1e-5);
  EXPECT_EQ(report.residuals.size(), pairs.size());
}

TEST(CalibrationFitTest, FitsHomographyFromWellSpreadPairs) {
  const cv::Mat true_h = (cv::Mat_<double>(3, 3) << 1.2, 0.1, 20.0,
                           -0.05, 0.9, -10.0,
                           0.001, -0.0007, 1.0);
  const std::vector<cv::Point2d> sources = {
      {0.0, 0.0}, {100.0, 0.0}, {0.0, 100.0}, {100.0, 100.0},
      {50.0, 20.0}, {20.0, 80.0}, {140.0, 60.0}, {-30.0, 40.0}};

  std::vector<PlanarPair> pairs;
  for (std::size_t i = 0; i < sources.size(); ++i) {
    const cv::Point2d source = sources[i];
    const double den = true_h.at<double>(2, 0) * source.x +
                       true_h.at<double>(2, 1) * source.y +
                       true_h.at<double>(2, 2);
    const cv::Point2d target(
        (true_h.at<double>(0, 0) * source.x + true_h.at<double>(0, 1) * source.y +
         true_h.at<double>(0, 2)) /
            den,
        (true_h.at<double>(1, 0) * source.x + true_h.at<double>(1, 1) * source.y +
         true_h.at<double>(1, 2)) /
            den);
    pairs.push_back(PlanarPair{"p" + std::to_string(i + 1), source, target});
  }

  letbe::calibration::FitReport report;
  std::string error;
  ASSERT_TRUE(FitPlanar(PlanarModel::kHomography, pairs, &report, &error)) << error;

  EXPECT_EQ(report.valid_count, pairs.size());
  EXPECT_LT(report.training_rms, 1e-3);
  ASSERT_TRUE(report.leave_one_out_rms.has_value());
  EXPECT_LT(*report.leave_one_out_rms, 1e-2);
  EXPECT_EQ(FlattenCoefficients(report).size(), 9u);
}

TEST(CalibrationFitTest, RejectsHomographyWithThreePairs) {
  const std::vector<PlanarPair> pairs = {
      {"p01", {0.0, 0.0}, {10.0, 10.0}},
      {"p02", {1.0, 0.0}, {20.0, 10.0}},
      {"p03", {0.0, 1.0}, {10.0, 20.0}},
  };

  letbe::calibration::FitReport report;
  std::string error;
  EXPECT_FALSE(FitPlanar(PlanarModel::kHomography, pairs, &report, &error));
  EXPECT_NE(error.find("at least 4"), std::string::npos);
}

TEST(CalibrationFitTest, BestFitChoosesHomographyForPerspectiveData) {
  const cv::Mat true_h = (cv::Mat_<double>(3, 3) << 1.1, -0.08, 14.0,
                           0.04, 0.92, -6.0,
                           0.0015, -0.001, 1.0);
  const std::vector<cv::Point2d> sources = {
      {0.0, 0.0}, {120.0, 0.0}, {0.0, 120.0}, {120.0, 120.0},
      {40.0, 30.0}, {90.0, 25.0}, {30.0, 95.0}, {150.0, 60.0}};

  std::vector<PlanarPair> pairs;
  for (std::size_t i = 0; i < sources.size(); ++i) {
    const cv::Point2d source = sources[i];
    const double den = true_h.at<double>(2, 0) * source.x +
                       true_h.at<double>(2, 1) * source.y +
                       true_h.at<double>(2, 2);
    const cv::Point2d target(
        (true_h.at<double>(0, 0) * source.x + true_h.at<double>(0, 1) * source.y +
         true_h.at<double>(0, 2)) /
            den,
        (true_h.at<double>(1, 0) * source.x + true_h.at<double>(1, 1) * source.y +
         true_h.at<double>(1, 2)) /
            den);
    pairs.push_back(PlanarPair{"p" + std::to_string(i + 1), source, target});
  }

  letbe::calibration::BestPlanarFitReport best;
  std::string error;
  ASSERT_TRUE(FitBestPlanar({PlanarModel::kAffine, PlanarModel::kHomography},
                            pairs, &best, &error))
      << error;

  EXPECT_EQ(best.selected.model, PlanarModel::kHomography);
  ASSERT_EQ(best.candidates.size(), 2u);
  ASSERT_TRUE(best.candidates[0].ok);
  ASSERT_TRUE(best.candidates[1].ok);
  EXPECT_LT(best.candidates[1].score, best.candidates[0].score);
}

TEST(CalibrationFitTest, BestFitUsesAffineWhenHomographyNeedsMorePairs) {
  const std::vector<PlanarPair> pairs = {
      {"p01", {0.0, 0.0}, {5.0, -2.0}},
      {"p02", {1.0, 0.0}, {7.0, -3.0}},
      {"p03", {0.0, 1.0}, {8.0, 2.0}},
  };

  letbe::calibration::BestPlanarFitReport best;
  std::string error;
  ASSERT_TRUE(FitBestPlanar({PlanarModel::kAffine, PlanarModel::kHomography},
                            pairs, &best, &error))
      << error;

  EXPECT_EQ(best.selected.model, PlanarModel::kAffine);
  ASSERT_EQ(best.candidates.size(), 2u);
  EXPECT_TRUE(best.candidates[0].ok);
  EXPECT_FALSE(best.candidates[1].ok);
  EXPECT_NE(best.candidates[1].error.find("at least 4"), std::string::npos);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
