#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include "letbe/dataset_capture_record.h"

namespace letbe {
namespace {

DatasetCaptureRecord ExampleRecord() {
  DatasetCaptureRecord record;
  record.id = 12;
  record.basename = "blocktop_000012_20260812_210315";
  record.image_relative_path = "images/" + record.basename + ".png";
  record.captured_at_iso8601 = "2026-08-12T21:03:15.123+08:00";
  record.captured_at_epoch_ms = 1786539795123;
  record.timezone = "Asia/Shanghai";
  record.width = 1280;
  record.height = 720;
  record.image_topic = "/camera/color/image_rect_color";
  record.exposure = 25;
  record.gain = 15;
  record.auto_exposure = false;
  record.white_balance = 4600;
  record.auto_white_balance = true;
  record.note = "偏暗，L块漏检";
  record.pixel_checksum_fnv1a64 = "0123456789abcdef";
  return record;
}

TEST(DatasetCaptureRecordTest, BuildsStableFilename) {
  EXPECT_EQ(BuildCaptureBasename(12, "20260812_210315"),
            "blocktop_000012_20260812_210315");
}

TEST(DatasetCaptureRecordTest, JsonRoundTripsOnlySourceAndCameraMetadata) {
  const DatasetCaptureRecord record = ExampleRecord();
  const std::string json = SerializeCaptureRecordJson(record);
  EXPECT_NE(json.find(record.note), std::string::npos);
  EXPECT_EQ(json.find("detected_count"), std::string::npos);
  EXPECT_EQ(json.find("vision"), std::string::npos);

  DatasetCaptureRecord parsed;
  std::string error;
  ASSERT_TRUE(ParseCaptureRecordJson(json, &parsed, &error)) << error;
  EXPECT_EQ(parsed.id, record.id);
  EXPECT_EQ(parsed.basename, record.basename);
  EXPECT_EQ(parsed.image_relative_path, record.image_relative_path);
  EXPECT_EQ(parsed.captured_at_epoch_ms, record.captured_at_epoch_ms);
  EXPECT_EQ(parsed.note, record.note);
  EXPECT_EQ(parsed.pixel_checksum_fnv1a64,
            record.pixel_checksum_fnv1a64);
  EXPECT_EQ(SerializeCaptureRecordJson(parsed), json);
}

TEST(DatasetCaptureRecordTest, JsonEscapesControlCharactersAndQuotes) {
  DatasetCaptureRecord record = ExampleRecord();
  record.note = "逗号, 引号\" 反斜杠\\\n换行";
  const std::string json = SerializeCaptureRecordJson(record);
  EXPECT_NE(json.find("\\\""), std::string::npos);
  EXPECT_NE(json.find("\\\\"), std::string::npos);
  EXPECT_NE(json.find("\\n"), std::string::npos);

  DatasetCaptureRecord parsed;
  ASSERT_TRUE(ParseCaptureRecordJson(json, &parsed, nullptr));
  EXPECT_EQ(parsed.note, record.note);
}

TEST(DatasetCaptureRecordTest, ParserRejectsMissingRequiredFields) {
  DatasetCaptureRecord parsed;
  std::string error;
  EXPECT_FALSE(ParseCaptureRecordJson("{\"id\":1}", &parsed, &error));
  EXPECT_FALSE(error.empty());
  EXPECT_FALSE(ParseCaptureRecordJson(SerializeCaptureRecordJson(ExampleRecord()),
                                      nullptr, &error));
}

TEST(DatasetCaptureRecordTest, CsvQuotesCommaQuoteAndNewline) {
  DatasetCaptureRecord record = ExampleRecord();
  record.note = "a,b\"c\nd";
  const std::string csv = BuildManifestCsv({record});
  EXPECT_NE(csv.find("\"a,b\"\"c\nd\""), std::string::npos);
  EXPECT_NE(csv.find("id,state,basename"), std::string::npos);
  EXPECT_NE(csv.find(",active,"), std::string::npos);
}

TEST(DatasetCaptureRecordTest, PixelHashIgnoresRowPaddingButIncludesShape) {
  cv::Mat storage(4, 8, CV_8UC3, cv::Scalar(7, 8, 9));
  const cv::Mat non_contiguous = storage(cv::Rect(1, 1, 4, 2));
  const cv::Mat contiguous = non_contiguous.clone();
  ASSERT_FALSE(non_contiguous.isContinuous());
  EXPECT_EQ(Fnv1a64Pixels(non_contiguous), Fnv1a64Pixels(contiguous));
  EXPECT_NE(Fnv1a64Pixels(contiguous),
            Fnv1a64Pixels(contiguous.reshape(1, 4)));
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

