#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <sstream>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "letbe/tray_grid_mvp.h"

namespace {

using letbe::calibration::DetectTrayGrid;
using letbe::calibration::DrawTrayGridResult;
using letbe::calibration::MapTrayGridPoint;
using letbe::calibration::TrayGridPoint;
using letbe::calibration::TrayGridResult;
using letbe::calibration::WriteTrayGridCsv;

cv::Point2d SyntheticCenter(int image_column, int image_row) {
  return cv::Point2d(240.0 + 31.0 * image_column + 0.40 * image_row,
                     150.0 + 30.0 * image_row + 0.20 * image_column);
}

cv::Mat MakeGridImage(int missing_column = -1, int missing_row = -1) {
  cv::Mat image(720, 1280, CV_8UC3, cv::Scalar(238, 238, 238));
  cv::rectangle(image, cv::Rect(215, 125, 350, 445),
                cv::Scalar(218, 222, 218), cv::FILLED);
  for (int row = 0; row < 14; ++row) {
    for (int column = 0; column < 10; ++column) {
      if (column == missing_column && row == missing_row) {
        continue;
      }
      const cv::Point center(cvRound(SyntheticCenter(column, row).x),
                             cvRound(SyntheticCenter(column, row).y));
      cv::circle(image, center, 5, cv::Scalar(135, 135, 135), 2,
                 cv::LINE_AA);
    }
  }
  cv::rectangle(image, cv::Rect(30, 80, 140, 50),
                cv::Scalar(30, 30, 180), cv::FILLED);
  cv::rectangle(image, cv::Rect(650, 250, 90, 160),
                cv::Scalar(40, 130, 40), cv::FILLED);
  return image;
}

cv::Mat MakeGridImageWithDistractors() {
  cv::Mat image = MakeGridImage(4, 6);
  for (int row = 0; row < 9; ++row) {
    for (int column = 0; column < 11; ++column) {
      const cv::Point center(40 + 17 * column + (row % 2) * 3,
                             70 + 19 * row);
      cv::circle(image, center, 4, cv::Scalar(120, 120, 120), 2,
                 cv::LINE_AA);
    }
  }
  for (int row = 0; row < 8; ++row) {
    for (int column = 0; column < 8; ++column) {
      const cv::Point center(790 + 19 * column, 330 + 18 * row);
      cv::circle(image, center, 4, cv::Scalar(125, 125, 125), 2,
                 cv::LINE_AA);
    }
  }
  return image;
}

const TrayGridPoint& FindPoint(const TrayGridResult& result,
                               int grid_x,
                               int grid_y) {
  const auto point = std::find_if(
      result.points.begin(), result.points.end(),
      [grid_x, grid_y](const TrayGridPoint& item) {
        return item.grid_x == grid_x && item.grid_y == grid_y;
      });
  if (point == result.points.end()) {
    throw std::runtime_error("grid point not found");
  }
  return *point;
}

TEST(TrayGridMvpTest, DetectsCompleteGridAndUsesBottomRightOrigin) {
  const TrayGridResult result = DetectTrayGrid(MakeGridImage());

  ASSERT_TRUE(result.ok) << result.status
                         << " candidates=" << result.candidate_count
                         << " grid_candidates="
                         << result.grid_candidate_count;
  EXPECT_EQ(result.columns, 10);
  EXPECT_EQ(result.rows, 14);
  EXPECT_EQ(result.points.size(), 140U);

  const TrayGridPoint& origin = FindPoint(result, 0, 0);
  const cv::Point2d expected = SyntheticCenter(9, 13);
  EXPECT_NEAR(origin.center.x, expected.x, 0.75);
  EXPECT_NEAR(origin.center.y, expected.y, 0.75);

  const TrayGridPoint& top_left = FindPoint(result, 9, 13);
  const cv::Point2d expected_top_left = SyntheticCenter(0, 0);
  EXPECT_NEAR(top_left.center.x, expected_top_left.x, 0.75);
  EXPECT_NEAR(top_left.center.y, expected_top_left.y, 0.75);
  EXPECT_LT(result.max_grid_residual_px, 1.0);
}

TEST(TrayGridMvpTest, FitsStandardLatticeWhenOneHoleIsMissing) {
  const TrayGridResult result = DetectTrayGrid(MakeGridImage(4, 6));

  ASSERT_TRUE(result.ok) << result.status
                         << " candidates=" << result.candidate_count
                         << " grid_candidates="
                         << result.grid_candidate_count;
  EXPECT_EQ(result.status, "OK_MODEL_FIT");
  EXPECT_EQ(result.points.size(), 140U);

  const TrayGridPoint& missing = FindPoint(result, 5, 7);
  const cv::Point2d expected = SyntheticCenter(4, 6);
  EXPECT_NEAR(missing.center.x, expected.x, 1.0);
  EXPECT_NEAR(missing.center.y, expected.y, 1.0);
  EXPECT_LE(result.max_grid_residual_px, 2.0);
}

TEST(TrayGridMvpTest, FitsStandardLatticeWithManyDistractorCandidates) {
  const TrayGridResult result = DetectTrayGrid(MakeGridImageWithDistractors());

  ASSERT_TRUE(result.ok) << result.status
                         << " candidates=" << result.candidate_count
                         << " grid_candidates="
                         << result.grid_candidate_count;
  EXPECT_EQ(result.status, "OK_MODEL_FIT");
  EXPECT_EQ(result.points.size(), 140U);
  EXPECT_GE(result.grid_candidate_count, 130);

  const TrayGridPoint& missing = FindPoint(result, 5, 7);
  const cv::Point2d expected = SyntheticCenter(4, 6);
  EXPECT_NEAR(missing.center.x, expected.x, 1.0);
  EXPECT_NEAR(missing.center.y, expected.y, 1.0);
}

TEST(TrayGridMvpTest, RejectsInvalidImage) {
  const TrayGridResult result = DetectTrayGrid(cv::Mat());

  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, "INVALID_IMAGE");
}

TEST(TrayGridMvpTest, DrawsTinyRedDotsWithoutCrossArms) {
  const cv::Mat image = MakeGridImage();
  const TrayGridResult result = DetectTrayGrid(image);
  ASSERT_TRUE(result.ok) << result.status
                         << " candidates=" << result.candidate_count;

  const cv::Mat annotated = DrawTrayGridResult(image, result);
  const TrayGridPoint& origin = FindPoint(result, 0, 0);
  const cv::Point center(cvRound(origin.center.x), cvRound(origin.center.y));
  EXPECT_EQ(annotated.at<cv::Vec3b>(center), cv::Vec3b(0, 0, 255));
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      if (dx == 0 && dy == 0) {
        continue;
      }
      const cv::Point neighbor = center + cv::Point(dx, dy);
      EXPECT_EQ(annotated.at<cv::Vec3b>(neighbor),
                image.at<cv::Vec3b>(neighbor));
    }
  }
}

TEST(TrayGridMvpTest, WritesCsvInBottomRightOriginOrder) {
  const TrayGridResult result = DetectTrayGrid(MakeGridImage());
  ASSERT_TRUE(result.ok) << result.status;
  std::ostringstream csv;

  ASSERT_TRUE(WriteTrayGridCsv(result, csv));

  std::istringstream lines(csv.str());
  std::string line;
  ASSERT_TRUE(std::getline(lines, line));
  EXPECT_EQ(line,
            "grid_x,grid_y,pixel_x,pixel_y,major_axis_px,minor_axis_px,"
            "fit_residual_px,status");
  ASSERT_TRUE(std::getline(lines, line));
  EXPECT_EQ(line.rfind("0,0,", 0), 0U);
  int data_rows = 1;
  while (std::getline(lines, line)) {
    ++data_rows;
  }
  EXPECT_EQ(data_rows, 140);
}

TEST(TrayGridMvpTest, RefusesToWriteFailedDetection) {
  TrayGridResult failed;
  std::ostringstream csv;

  EXPECT_FALSE(WriteTrayGridCsv(failed, csv));
  EXPECT_TRUE(csv.str().empty());
}

TEST(TrayGridMvpTest, MapsIntegerAndFractionalGridCoordinates) {
  const TrayGridResult result = DetectTrayGrid(MakeGridImage());
  ASSERT_TRUE(result.ok) << result.status;

  cv::Point2d integer_pixel;
  std::string error;
  ASSERT_TRUE(MapTrayGridPoint(result, 0.0, 0.0, &integer_pixel, &error))
      << error;
  EXPECT_NEAR(integer_pixel.x, FindPoint(result, 0, 0).center.x, 1.0);
  EXPECT_NEAR(integer_pixel.y, FindPoint(result, 0, 0).center.y, 1.0);

  cv::Point2d half_pixel;
  ASSERT_TRUE(MapTrayGridPoint(result, 4.5, 6.5, &half_pixel, &error))
      << error;
  const cv::Point2d expected =
      0.25 * (FindPoint(result, 4, 6).center +
              FindPoint(result, 5, 6).center +
              FindPoint(result, 4, 7).center +
              FindPoint(result, 5, 7).center);
  EXPECT_NEAR(half_pixel.x, expected.x, 1.0);
  EXPECT_NEAR(half_pixel.y, expected.y, 1.0);
}

TEST(TrayGridMvpTest, RejectsFailedNonFiniteAndOutOfRangeMapping) {
  TrayGridResult failed;
  cv::Point2d pixel;
  std::string error;
  EXPECT_FALSE(MapTrayGridPoint(failed, 0.0, 0.0, &pixel, &error));

  const TrayGridResult valid = DetectTrayGrid(MakeGridImage());
  ASSERT_TRUE(valid.ok);
  EXPECT_FALSE(MapTrayGridPoint(valid, -0.01, 0.0, &pixel, &error));
  EXPECT_FALSE(MapTrayGridPoint(valid, 9.01, 0.0, &pixel, &error));
  EXPECT_FALSE(MapTrayGridPoint(valid, 0.0, 13.01, &pixel, &error));
  EXPECT_FALSE(MapTrayGridPoint(
      valid, std::numeric_limits<double>::quiet_NaN(), 0.0, &pixel, &error));
}

TEST(TrayGridMvpTest, DrawsSelectedPointAsSmallDot) {
  const cv::Mat image = MakeGridImage();
  const TrayGridResult result = DetectTrayGrid(image);
  ASSERT_TRUE(result.ok);

  const cv::Mat annotated = DrawTrayGridResult(image, result, 3, 4);
  const cv::Point center(cvRound(FindPoint(result, 3, 4).center.x),
                         cvRound(FindPoint(result, 3, 4).center.y));
  EXPECT_EQ(annotated.at<cv::Vec3b>(center + cv::Point(1, 0)),
            cv::Vec3b(0, 0, 255));
  EXPECT_EQ(annotated.at<cv::Vec3b>(center + cv::Point(3, 0)),
            image.at<cv::Vec3b>(center + cv::Point(3, 0)));
}

TEST(TrayGridMvpTest, DetectsCompleteCurrentTrayImage) {
  const cv::Mat image = cv::imread(LETBE_TRAY_GRID_MVP_IMAGE);
  ASSERT_FALSE(image.empty());

  const TrayGridResult result = DetectTrayGrid(image);

  ASSERT_TRUE(result.ok) << result.status
                         << " candidates=" << result.candidate_count
                         << " grid_candidates="
                         << result.grid_candidate_count;
  EXPECT_EQ(result.columns, 10);
  EXPECT_EQ(result.rows, 14);
  ASSERT_EQ(result.points.size(), 140U);
  for (const TrayGridPoint& point : result.points) {
    EXPECT_GT(point.center.x, 490.0);
    EXPECT_LT(point.center.x, 850.0);
    EXPECT_GT(point.center.y, 155.0);
    EXPECT_LT(point.center.y, 635.0);
  }
  const TrayGridPoint& weak_edge_point = FindPoint(result, 0, 11);
  EXPECT_NEAR(weak_edge_point.center.x, 807.50, 0.50);
  EXPECT_NEAR(weak_edge_point.center.y, 246.50, 0.50);
  EXPECT_LE(result.max_grid_residual_px, 1.0);

  cv::Mat outside_tray = result.candidate_mask.clone();
  cv::rectangle(outside_tray, cv::Rect(490, 155, 360, 480),
                cv::Scalar::all(0), cv::FILLED);
  EXPECT_EQ(cv::countNonZero(outside_tray), 0);
}

TEST(TrayGridMvpTest, DetectsLiveTrayFrameWithCenterMarkInterference) {
  const cv::Mat image = cv::imread(LETBE_TRAY_GRID_LIVE_FAILURE_IMAGE);
  ASSERT_FALSE(image.empty());

  const TrayGridResult result = DetectTrayGrid(image);

  ASSERT_TRUE(result.ok) << result.status
                         << " candidates=" << result.candidate_count
                         << " row_candidates=" << result.row_candidate_count;
  EXPECT_EQ(result.points.size(), 140U);
  EXPECT_LE(result.max_grid_residual_px, 2.0);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
