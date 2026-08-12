#include <gtest/gtest.h>

#include <atomic>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <unistd.h>

#include <opencv2/imgcodecs.hpp>

#include "letbe/block_dataset_store.h"

namespace fs = std::filesystem;

namespace letbe {
namespace {

class TemporaryDirectory {
 public:
  TemporaryDirectory() {
    static std::atomic<unsigned int> sequence{0};
    path_ = fs::temp_directory_path() /
            ("letbe_dataset_store_test_" + std::to_string(getpid()) + "_" +
             std::to_string(sequence.fetch_add(1)));
    fs::create_directories(path_);
  }
  ~TemporaryDirectory() {
    std::error_code ignored;
    fs::remove_all(path_, ignored);
  }
  const fs::path& path() const { return path_; }

 private:
  fs::path path_;
};

DatasetSaveMetadata ExampleMetadata() {
  DatasetSaveMetadata metadata;
  metadata.captured_at_iso8601 = "2026-08-12T21:03:15.123+08:00";
  metadata.captured_at_epoch_ms = 1786539795123;
  metadata.timezone = "Asia/Shanghai";
  metadata.image_topic = "/camera/color/image_rect_color";
  metadata.exposure = 25;
  metadata.gain = 15;
  metadata.auto_exposure = false;
  metadata.white_balance = 4600;
  metadata.auto_white_balance = true;
  metadata.note = "逆光样本";
  return metadata;
}

TEST(BlockDatasetStoreTest, SavesLosslessPairAndContinuesAfterReopen) {
  TemporaryDirectory root;
  const cv::Mat image(32, 48, CV_8UC3, cv::Scalar(10, 20, 30));
  std::string error;

  BlockDatasetStore first({1024, 20});
  ASSERT_TRUE(first.Open(root.path().string(), &error)) << error;
  DatasetSaveResult one;
  ASSERT_TRUE(first.Save(image, ExampleMetadata(), &one, &error)) << error;
  EXPECT_EQ(one.record.id, 1U);
  EXPECT_TRUE(fs::exists(one.image_path));
  EXPECT_TRUE(fs::exists(one.metadata_path));
  const cv::Mat loaded = cv::imread(one.image_path.string(), cv::IMREAD_UNCHANGED);
  ASSERT_FALSE(loaded.empty());
  EXPECT_EQ(Fnv1a64Pixels(loaded), Fnv1a64Pixels(image));

  BlockDatasetStore reopened({1024, 20});
  ASSERT_TRUE(reopened.Open(root.path().string(), &error)) << error;
  DatasetSaveResult two;
  ASSERT_TRUE(reopened.Save(image, ExampleMetadata(), &two, &error)) << error;
  EXPECT_EQ(two.record.id, 2U);
  EXPECT_EQ(reopened.status().valid_count, 2U);
  EXPECT_EQ(reopened.status().next_id, 3U);
  EXPECT_EQ(reopened.Recent().front().id, 2U);
}

TEST(BlockDatasetStoreTest, TrashMovesPairAndNeverReusesIdentifier) {
  TemporaryDirectory root;
  const cv::Mat image(3, 4, CV_8UC3, cv::Scalar(1, 2, 3));
  BlockDatasetStore store({0, 20});
  ASSERT_TRUE(store.Open(root.path().string(), nullptr));
  DatasetSaveResult saved;
  ASSERT_TRUE(store.Save(image, ExampleMetadata(), &saved, nullptr));
  ASSERT_TRUE(store.Trash(1, nullptr));
  EXPECT_FALSE(fs::exists(saved.image_path));
  EXPECT_FALSE(fs::exists(saved.metadata_path));
  EXPECT_TRUE(fs::exists(root.path() / ".trash/images" /
                         saved.image_path.filename()));
  EXPECT_TRUE(fs::exists(root.path() / ".trash/metadata" /
                         saved.metadata_path.filename()));
  EXPECT_TRUE(store.Recent().empty());

  BlockDatasetStore reopened({0, 20});
  ASSERT_TRUE(reopened.Open(root.path().string(), nullptr));
  DatasetSaveResult next;
  ASSERT_TRUE(reopened.Save(image, ExampleMetadata(), &next, nullptr));
  EXPECT_EQ(next.record.id, 2U);
}

TEST(BlockDatasetStoreTest, DiagnosesOrphansWithoutCountingThem) {
  TemporaryDirectory root;
  fs::create_directories(root.path() / "images");
  cv::imwrite((root.path() / "images/orphan.png").string(),
              cv::Mat(2, 2, CV_8UC1, cv::Scalar(1)));
  fs::create_directories(root.path() / "metadata");
  std::ofstream(root.path() / "metadata/broken.json") << "{bad";

  BlockDatasetStore store({0, 20});
  ASSERT_TRUE(store.Open(root.path().string(), nullptr));
  EXPECT_EQ(store.status().valid_count, 0U);
  EXPECT_GE(store.status().diagnostics.size(), 2U);
  EXPECT_TRUE(fs::exists(root.path() / "images/orphan.png"));
}

TEST(BlockDatasetStoreTest, RejectsEmptyImageAndLowFreeSpace) {
  TemporaryDirectory root;
  BlockDatasetStore store(
      {std::numeric_limits<std::uintmax_t>::max(), 20});
  ASSERT_TRUE(store.Open(root.path().string(), nullptr));
  DatasetSaveResult result;
  std::string error;
  EXPECT_FALSE(store.Save(cv::Mat(), ExampleMetadata(), &result, &error));
  EXPECT_EQ(error, "empty_image");
  EXPECT_FALSE(store.Save(cv::Mat(1, 1, CV_8UC3), ExampleMetadata(), &result,
                          &error));
  EXPECT_EQ(error, "insufficient_disk_space");
}

TEST(BlockDatasetStoreTest, ExpandsHomeAndRejectsNonAbsoluteRoots) {
  BlockDatasetStore store({0, 20});
  std::string error;
  EXPECT_FALSE(store.Open("relative/path", &error));
  EXPECT_EQ(error, "output_root_must_be_absolute");
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

