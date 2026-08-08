#include <atomic>
#include <filesystem>
#include <fstream>
#include <string>

#include <gtest/gtest.h>
#include <unistd.h>

#include "letbe/replay_run_guard.h"

namespace letbe {
namespace replay {
namespace {

namespace fs = std::filesystem;

class ReplayRunGuardTest : public ::testing::Test {
 protected:
  void SetUp() override {
    static std::atomic<unsigned long> sequence{0};
    root_ = fs::temp_directory_path() /
            ("letbe_replay_run_guard_" + std::to_string(::getpid()) + "_" +
             std::to_string(sequence.fetch_add(1)));
    ASSERT_TRUE(fs::create_directories(root_));
  }

  void TearDown() override {
    std::error_code ignored;
    fs::remove_all(root_, ignored);
  }

  void WriteFile(const fs::path& path, const std::string& contents) {
    ASSERT_TRUE(fs::create_directories(path.parent_path()) ||
                fs::is_directory(path.parent_path()));
    std::ofstream output(path);
    ASSERT_TRUE(output.is_open());
    output << contents;
    ASSERT_TRUE(static_cast<bool>(output));
  }

  fs::path root_;
};

TEST_F(ReplayRunGuardTest, RejectsOutputNestedInInputBeforeCreatingIt) {
  const fs::path input_root = root_ / "input";
  const fs::path output_root = input_root / "generated";
  ASSERT_TRUE(fs::create_directories(input_root));

  std::string error;
  EXPECT_FALSE(ValidateRunRoots(input_root, output_root, &error));
  EXPECT_NE(error.find("overlap"), std::string::npos) << error;
  EXPECT_FALSE(fs::exists(output_root));
}

TEST_F(ReplayRunGuardTest, RejectsInputNestedInOutputBeforeCreatingEitherRoot) {
  const fs::path output_root = root_ / "output";
  const fs::path input_root = output_root / "input";

  std::string error;
  EXPECT_FALSE(ValidateRunRoots(input_root, output_root, &error));
  EXPECT_NE(error.find("overlap"), std::string::npos) << error;
  EXPECT_FALSE(fs::exists(output_root));
  EXPECT_FALSE(fs::exists(input_root));
}

TEST_F(ReplayRunGuardTest, RejectsEqualRootsWithoutAddingOutputFiles) {
  const fs::path shared_root = root_ / "shared";
  ASSERT_TRUE(fs::create_directories(shared_root));

  std::string error;
  EXPECT_FALSE(ValidateRunRoots(shared_root, shared_root, &error));
  EXPECT_NE(error.find("overlap"), std::string::npos) << error;
  EXPECT_TRUE(fs::is_empty(shared_root));
}

TEST_F(ReplayRunGuardTest, RejectsCanonicalAliasOverlap) {
  const fs::path input_root = root_ / "input";
  const fs::path input_alias = root_ / "input_alias";
  ASSERT_TRUE(fs::create_directories(input_root));
  ASSERT_NO_THROW(fs::create_directory_symlink(input_root, input_alias));
  const fs::path output_root = input_alias / "generated";

  std::string error;
  EXPECT_FALSE(ValidateRunRoots(input_root, output_root, &error));
  EXPECT_NE(error.find("overlap"), std::string::npos) << error;
  EXPECT_FALSE(fs::exists(input_root / "generated"));
}

TEST_F(ReplayRunGuardTest, RejectsNonEmptyExistingOutputRootWithoutCleaningIt) {
  const fs::path input_root = root_ / "input";
  const fs::path output_root = root_ / "output";
  ASSERT_TRUE(fs::create_directories(input_root));
  const fs::path stale_file = output_root / "replay_summary.csv";
  WriteFile(stale_file, "stale summary");

  std::string error;
  EXPECT_FALSE(ValidateRunRoots(input_root, output_root, &error));
  EXPECT_NE(error.find("not empty"), std::string::npos) << error;
  EXPECT_TRUE(fs::exists(stale_file));
}

TEST_F(ReplayRunGuardTest, RejectsDirtyExistingPerFrameDirectory) {
  const fs::path input_root = root_ / "input";
  const fs::path output_root = root_ / "output";
  ASSERT_TRUE(fs::create_directories(input_root));
  const fs::path stale_artifact =
      output_root / "history" / "shot_001" / "00_raw" / "08_annotated.png";
  WriteFile(stale_artifact, "stale image");

  std::string error;
  EXPECT_FALSE(ValidateRunRoots(input_root, output_root, &error));
  EXPECT_NE(error.find("not empty"), std::string::npos) << error;
  EXPECT_TRUE(fs::exists(stale_artifact));
}

TEST_F(ReplayRunGuardTest, AllowsEmptyExistingOutputRoot) {
  const fs::path input_root = root_ / "input";
  const fs::path output_root = root_ / "output";
  ASSERT_TRUE(fs::create_directories(input_root));
  ASSERT_TRUE(fs::create_directories(output_root));

  std::string error;
  EXPECT_TRUE(ValidateRunRoots(input_root, output_root, &error)) << error;
  EXPECT_TRUE(error.empty());
  EXPECT_TRUE(fs::is_empty(output_root));
}

TEST_F(ReplayRunGuardTest, AllowsNonexistentOutputRootWithoutCreatingIt) {
  const fs::path input_root = root_ / "input";
  const fs::path output_root = root_ / "new_output";
  ASSERT_TRUE(fs::create_directories(input_root));

  std::string error;
  EXPECT_TRUE(ValidateRunRoots(input_root, output_root, &error)) << error;
  EXPECT_TRUE(error.empty());
  EXPECT_FALSE(fs::exists(output_root));
}

}  // namespace
}  // namespace replay
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
