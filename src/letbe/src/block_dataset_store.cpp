#include "letbe/block_dataset_store.h"

#include <algorithm>
#include <fstream>
#include <pwd.h>
#include <set>
#include <sstream>
#include <system_error>
#include <unistd.h>

#include <opencv2/imgcodecs.hpp>

namespace letbe {
namespace {

namespace fs = std::filesystem;

void SetError(const std::string& value, std::string* error) {
  if (error != nullptr) *error = value;
}

bool ReadText(const fs::path& path, std::string* text) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) return false;
  std::ostringstream buffer;
  buffer << stream.rdbuf();
  *text = buffer.str();
  return stream.good() || stream.eof();
}

bool WriteText(const fs::path& path, const std::string& text) {
  std::ofstream stream(path, std::ios::binary | std::ios::trunc);
  if (!stream) return false;
  stream.write(text.data(), static_cast<std::streamsize>(text.size()));
  stream.flush();
  return stream.good();
}

bool ExpandRoot(const std::string& requested, fs::path* root,
                std::string* error) {
  std::string expanded = requested;
  if (requested == "~" || requested.rfind("~/", 0) == 0) {
    const passwd* entry = getpwuid(getuid());
    if (entry == nullptr || entry->pw_dir == nullptr) {
      SetError("home_directory_unavailable", error);
      return false;
    }
    expanded = std::string(entry->pw_dir) + requested.substr(1);
  } else if (!requested.empty() && requested.front() == '~') {
    SetError("unsupported_home_expression", error);
    return false;
  }
  fs::path parsed(expanded);
  if (!parsed.is_absolute()) {
    SetError("output_root_must_be_absolute", error);
    return false;
  }
  *root = parsed.lexically_normal();
  return true;
}

std::string CompactTimestamp(const std::string& iso8601) {
  std::string digits;
  for (const char ch : iso8601) {
    if (ch >= '0' && ch <= '9') digits.push_back(ch);
    if (digits.size() == 14) break;
  }
  if (digits.size() != 14) return "00000000_000000";
  return digits.substr(0, 8) + "_" + digits.substr(8);
}

std::uint64_t IdFromFilename(const fs::path& path) {
  const std::string name = path.filename().string();
  constexpr const char* prefix = "blocktop_";
  if (name.rfind(prefix, 0) != 0) return 0;
  std::size_t end = std::string(prefix).size();
  while (end < name.size() && std::isdigit(static_cast<unsigned char>(name[end])))
    ++end;
  if (end == std::string(prefix).size()) return 0;
  try {
    return std::stoull(name.substr(std::string(prefix).size(),
                                  end - std::string(prefix).size()));
  } catch (...) {
    return 0;
  }
}

void ScanMaximumId(const fs::path& directory, std::uint64_t* maximum) {
  std::error_code ec;
  if (!fs::is_directory(directory, ec)) return;
  for (const auto& entry : fs::directory_iterator(directory, ec)) {
    if (entry.is_regular_file())
      *maximum = std::max(*maximum, IdFromFilename(entry.path()));
  }
}

bool RenameFile(const fs::path& from, const fs::path& to) {
  std::error_code ec;
  fs::rename(from, to, ec);
  return !ec;
}

}  // namespace

BlockDatasetStore::BlockDatasetStore(BlockDatasetStoreOptions options)
    : options_(options) {}

bool BlockDatasetStore::Open(const std::string& requested_root,
                             std::string* error) {
  fs::path root;
  if (!ExpandRoot(requested_root, &root, error)) return false;

  std::error_code ec;
  for (const char* relative : {"images", "metadata", ".trash/images",
                               ".trash/metadata", ".recovery/images",
                               ".recovery/metadata"}) {
    fs::create_directories(root / relative, ec);
    if (ec) {
      SetError("cannot_create_output_directory", error);
      return false;
    }
  }
  const fs::path probe = root / (".write_probe_" + std::to_string(getpid()));
  if (!WriteText(probe, "ok")) {
    SetError("output_root_not_writable", error);
    return false;
  }
  fs::remove(probe, ec);

  DatasetStoreStatus scanned;
  scanned.opened = true;
  scanned.root = root;
  std::vector<DatasetCaptureRecord> records;
  std::set<std::string> referenced_images;
  std::uint64_t maximum_id = 0;
  for (const auto& entry : fs::directory_iterator(root / "metadata", ec)) {
    if (!entry.is_regular_file() || entry.path().extension() != ".json") continue;
    maximum_id = std::max(maximum_id, IdFromFilename(entry.path()));
    std::string json;
    DatasetCaptureRecord record;
    std::string parse_error;
    if (!ReadText(entry.path(), &json) ||
        !ParseCaptureRecordJson(json, &record, &parse_error)) {
      scanned.diagnostics.push_back("invalid metadata: " +
                                    entry.path().filename().string());
      continue;
    }
    maximum_id = std::max(maximum_id, record.id);
    const std::string expected_relative = "images/" + record.basename + ".png";
    const fs::path image_path = root / expected_relative;
    const cv::Mat image = cv::imread(image_path.string(), cv::IMREAD_UNCHANGED);
    if (record.image_relative_path != expected_relative || image.empty() ||
        image.cols != record.width || image.rows != record.height ||
        Fnv1a64Pixels(image) != record.pixel_checksum_fnv1a64) {
      scanned.diagnostics.push_back("invalid image pair: " + record.basename);
      continue;
    }
    referenced_images.insert(image_path.filename().string());
    records.push_back(record);
  }
  ScanMaximumId(root / ".trash/metadata", &maximum_id);
  ScanMaximumId(root / ".recovery/metadata", &maximum_id);
  for (const auto& entry : fs::directory_iterator(root / "images", ec)) {
    if (entry.is_regular_file() && entry.path().extension() == ".png" &&
        referenced_images.count(entry.path().filename().string()) == 0) {
      scanned.diagnostics.push_back("orphan image: " +
                                    entry.path().filename().string());
      maximum_id = std::max(maximum_id, IdFromFilename(entry.path()));
    }
  }
  std::sort(records.begin(), records.end(),
            [](const auto& a, const auto& b) { return a.id < b.id; });
  scanned.valid_count = records.size();
  scanned.next_id = maximum_id + 1;
  scanned.free_bytes = fs::space(root, ec).available;

  std::lock_guard<std::mutex> lock(mutex_);
  status_ = scanned;
  active_records_ = std::move(records);
  if (!RewriteManifestLocked(error)) {
    status_.opened = false;
    return false;
  }
  if (error != nullptr) error->clear();
  return true;
}

bool BlockDatasetStore::RewriteManifestLocked(std::string* error) {
  const fs::path temporary = status_.root / "manifest.csv.tmp";
  const fs::path final = status_.root / "manifest.csv";
  if (!WriteText(temporary, BuildManifestCsv(active_records_)) ||
      !RenameFile(temporary, final)) {
    std::error_code ignored;
    fs::remove(temporary, ignored);
    SetError("manifest_write_failed", error);
    return false;
  }
  return true;
}

bool BlockDatasetStore::Save(const cv::Mat& image,
                             const DatasetSaveMetadata& metadata,
                             DatasetSaveResult* result,
                             std::string* error) {
  if (image.empty()) {
    SetError("empty_image", error);
    return false;
  }
  bool expected = false;
  if (!save_in_progress_.compare_exchange_strong(expected, true)) {
    SetError("save_in_progress", error);
    return false;
  }
  struct ResetFlag {
    std::atomic<bool>* flag;
    ~ResetFlag() { flag->store(false); }
  } reset{&save_in_progress_};

  std::lock_guard<std::mutex> lock(mutex_);
  if (!status_.opened) {
    SetError("store_not_open", error);
    return false;
  }
  std::error_code ec;
  status_.free_bytes = fs::space(status_.root, ec).available;
  if (ec || status_.free_bytes < options_.minimum_free_bytes) {
    SetError("insufficient_disk_space", error);
    return false;
  }

  DatasetCaptureRecord record;
  record.id = status_.next_id++;
  record.basename = BuildCaptureBasename(
      record.id, CompactTimestamp(metadata.captured_at_iso8601));
  record.image_relative_path = "images/" + record.basename + ".png";
  record.captured_at_iso8601 = metadata.captured_at_iso8601;
  record.captured_at_epoch_ms = metadata.captured_at_epoch_ms;
  record.timezone = metadata.timezone;
  record.width = image.cols;
  record.height = image.rows;
  record.encoding = image.type() == CV_8UC3 ? "bgr8" : "opencv_type_" +
                                                     std::to_string(image.type());
  record.image_topic = metadata.image_topic;
  record.exposure = metadata.exposure;
  record.gain = metadata.gain;
  record.auto_exposure = metadata.auto_exposure;
  record.white_balance = metadata.white_balance;
  record.auto_white_balance = metadata.auto_white_balance;
  record.note = metadata.note;
  record.pixel_checksum_fnv1a64 = Fnv1a64Pixels(image);

  const std::string temp_stem = ".tmp." + std::to_string(getpid()) + "." +
                                std::to_string(record.id);
  const fs::path temp_image = status_.root / "images" / (temp_stem + ".png");
  const fs::path temp_json = status_.root / "metadata" / (temp_stem + ".json");
  const fs::path final_image = status_.root / record.image_relative_path;
  const fs::path final_json = status_.root / "metadata" /
                              (record.basename + ".json");
  auto cleanup_temporary = [&]() {
    fs::remove(temp_image, ec);
    fs::remove(temp_json, ec);
  };
  if (!cv::imwrite(temp_image.string(), image, {cv::IMWRITE_PNG_COMPRESSION, 3})) {
    cleanup_temporary();
    SetError("png_write_failed", error);
    return false;
  }
  const cv::Mat verified = cv::imread(temp_image.string(), cv::IMREAD_UNCHANGED);
  if (verified.empty() || verified.size() != image.size() ||
      verified.type() != image.type() ||
      Fnv1a64Pixels(verified) != record.pixel_checksum_fnv1a64) {
    cleanup_temporary();
    SetError("png_verification_failed", error);
    return false;
  }
  if (!WriteText(temp_json, SerializeCaptureRecordJson(record)) ||
      !RenameFile(temp_image, final_image) ||
      !RenameFile(temp_json, final_json)) {
    cleanup_temporary();
    fs::remove(final_image, ec);
    fs::remove(final_json, ec);
    SetError("capture_pair_commit_failed", error);
    return false;
  }
  active_records_.push_back(record);
  status_.valid_count = active_records_.size();
  if (!RewriteManifestLocked(error)) {
    active_records_.pop_back();
    status_.valid_count = active_records_.size();
    RenameFile(final_image, status_.root / ".recovery/images" /
                                final_image.filename());
    RenameFile(final_json, status_.root / ".recovery/metadata" /
                               final_json.filename());
    return false;
  }
  if (result != nullptr) *result = {record, final_image, final_json};
  if (error != nullptr) error->clear();
  return true;
}

bool BlockDatasetStore::Trash(std::uint64_t id, std::string* error) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = std::find_if(active_records_.begin(), active_records_.end(),
                               [id](const auto& r) { return r.id == id; });
  if (it == active_records_.end()) {
    SetError("capture_not_found", error);
    return false;
  }
  const DatasetCaptureRecord record = *it;
  const fs::path image = status_.root / record.image_relative_path;
  const fs::path json = status_.root / "metadata" / (record.basename + ".json");
  const fs::path trash_image = status_.root / ".trash/images" / image.filename();
  const fs::path trash_json = status_.root / ".trash/metadata" / json.filename();
  if (!RenameFile(image, trash_image) || !RenameFile(json, trash_json)) {
    if (fs::exists(trash_image)) RenameFile(trash_image, image);
    SetError("trash_move_failed", error);
    return false;
  }
  active_records_.erase(it);
  status_.valid_count = active_records_.size();
  if (!RewriteManifestLocked(error)) {
    RenameFile(trash_image, image);
    RenameFile(trash_json, json);
    active_records_.push_back(record);
    std::sort(active_records_.begin(), active_records_.end(),
              [](const auto& a, const auto& b) { return a.id < b.id; });
    status_.valid_count = active_records_.size();
    return false;
  }
  if (error != nullptr) error->clear();
  return true;
}

std::vector<DatasetCaptureRecord> BlockDatasetStore::Recent() const {
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<DatasetCaptureRecord> recent;
  const std::size_t count = std::min(options_.recent_limit,
                                     active_records_.size());
  recent.reserve(count);
  for (std::size_t index = 0; index < count; ++index)
    recent.push_back(active_records_[active_records_.size() - 1 - index]);
  return recent;
}

DatasetStoreStatus BlockDatasetStore::status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  DatasetStoreStatus copy = status_;
  copy.save_in_progress = save_in_progress_.load();
  return copy;
}

}  // namespace letbe

