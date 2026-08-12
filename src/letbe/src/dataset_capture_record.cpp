#include "letbe/dataset_capture_record.h"

#include <cctype>
#include <iomanip>
#include <limits>
#include <sstream>

namespace letbe {
namespace {

void SetError(const std::string& value, std::string* error) {
  if (error != nullptr) {
    *error = value;
  }
}

std::string EscapeJson(const std::string& value) {
  std::ostringstream out;
  for (const unsigned char ch : value) {
    switch (ch) {
      case '"': out << "\\\""; break;
      case '\\': out << "\\\\"; break;
      case '\b': out << "\\b"; break;
      case '\f': out << "\\f"; break;
      case '\n': out << "\\n"; break;
      case '\r': out << "\\r"; break;
      case '\t': out << "\\t"; break;
      default:
        if (ch < 0x20) {
          out << "\\u" << std::hex << std::setw(4) << std::setfill('0')
              << static_cast<int>(ch) << std::dec;
        } else {
          out << static_cast<char>(ch);
        }
    }
  }
  return out.str();
}

bool FindValue(const std::string& json, const std::string& key,
               std::size_t* position) {
  const std::string marker = "\"" + key + "\"";
  std::size_t pos = json.find(marker);
  if (pos == std::string::npos) return false;
  pos = json.find(':', pos + marker.size());
  if (pos == std::string::npos) return false;
  ++pos;
  while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos])))
    ++pos;
  *position = pos;
  return true;
}

bool ReadString(const std::string& json, const std::string& key,
                std::string* value) {
  std::size_t pos = 0;
  if (!FindValue(json, key, &pos) || pos >= json.size() || json[pos] != '"')
    return false;
  ++pos;
  std::string decoded;
  while (pos < json.size()) {
    const char ch = json[pos++];
    if (ch == '"') {
      *value = decoded;
      return true;
    }
    if (ch != '\\') {
      decoded.push_back(ch);
      continue;
    }
    if (pos >= json.size()) return false;
    const char escaped = json[pos++];
    switch (escaped) {
      case '"': decoded.push_back('"'); break;
      case '\\': decoded.push_back('\\'); break;
      case '/': decoded.push_back('/'); break;
      case 'b': decoded.push_back('\b'); break;
      case 'f': decoded.push_back('\f'); break;
      case 'n': decoded.push_back('\n'); break;
      case 'r': decoded.push_back('\r'); break;
      case 't': decoded.push_back('\t'); break;
      default: return false;
    }
  }
  return false;
}

template <typename Integer>
bool ReadInteger(const std::string& json, const std::string& key,
                 Integer* value) {
  std::size_t pos = 0;
  if (!FindValue(json, key, &pos)) return false;
  std::size_t end = pos;
  if (end < json.size() && json[end] == '-') ++end;
  const std::size_t digits = end;
  while (end < json.size() && std::isdigit(static_cast<unsigned char>(json[end])))
    ++end;
  if (end == digits) return false;
  try {
    if (std::numeric_limits<Integer>::is_signed) {
      *value = static_cast<Integer>(std::stoll(json.substr(pos, end - pos)));
    } else {
      *value = static_cast<Integer>(std::stoull(json.substr(pos, end - pos)));
    }
  } catch (...) {
    return false;
  }
  return true;
}

bool ReadBool(const std::string& json, const std::string& key, bool* value) {
  std::size_t pos = 0;
  if (!FindValue(json, key, &pos)) return false;
  if (json.compare(pos, 4, "true") == 0) {
    *value = true;
    return true;
  }
  if (json.compare(pos, 5, "false") == 0) {
    *value = false;
    return true;
  }
  return false;
}

std::string CsvField(const std::string& value) {
  if (value.find_first_of(",\"\r\n") == std::string::npos) return value;
  std::string escaped = "\"";
  for (const char ch : value) {
    if (ch == '"') escaped += "\"\"";
    else escaped.push_back(ch);
  }
  return escaped + "\"";
}

void HashBytes(std::uint64_t* hash, const void* data, std::size_t size) {
  const auto* bytes = static_cast<const unsigned char*>(data);
  for (std::size_t i = 0; i < size; ++i) {
    *hash ^= bytes[i];
    *hash *= 1099511628211ULL;
  }
}

}  // namespace

std::string BuildCaptureBasename(std::uint64_t id,
                                 const std::string& compact_timestamp) {
  std::ostringstream out;
  out << "blocktop_" << std::setw(6) << std::setfill('0') << id << '_'
      << compact_timestamp;
  return out.str();
}

std::string SerializeCaptureRecordJson(const DatasetCaptureRecord& r) {
  std::ostringstream out;
  out << "{\n"
      << "  \"schema_version\": " << r.schema_version << ",\n"
      << "  \"id\": " << r.id << ",\n"
      << "  \"basename\": \"" << EscapeJson(r.basename) << "\",\n"
      << "  \"image_relative_path\": \"" << EscapeJson(r.image_relative_path) << "\",\n"
      << "  \"captured_at_iso8601\": \"" << EscapeJson(r.captured_at_iso8601) << "\",\n"
      << "  \"captured_at_epoch_ms\": " << r.captured_at_epoch_ms << ",\n"
      << "  \"timezone\": \"" << EscapeJson(r.timezone) << "\",\n"
      << "  \"width\": " << r.width << ",\n"
      << "  \"height\": " << r.height << ",\n"
      << "  \"encoding\": \"" << EscapeJson(r.encoding) << "\",\n"
      << "  \"image_topic\": \"" << EscapeJson(r.image_topic) << "\",\n"
      << "  \"exposure\": " << r.exposure << ",\n"
      << "  \"gain\": " << r.gain << ",\n"
      << "  \"auto_exposure\": " << (r.auto_exposure ? "true" : "false") << ",\n"
      << "  \"white_balance\": " << r.white_balance << ",\n"
      << "  \"auto_white_balance\": " << (r.auto_white_balance ? "true" : "false") << ",\n"
      << "  \"note\": \"" << EscapeJson(r.note) << "\",\n"
      << "  \"pixel_checksum_fnv1a64\": \"" << EscapeJson(r.pixel_checksum_fnv1a64) << "\"\n"
      << "}\n";
  return out.str();
}

bool ParseCaptureRecordJson(const std::string& json,
                            DatasetCaptureRecord* r,
                            std::string* error) {
  if (r == nullptr) {
    SetError("record output is null", error);
    return false;
  }
  DatasetCaptureRecord parsed;
  if (!ReadInteger(json, "schema_version", &parsed.schema_version) ||
      !ReadInteger(json, "id", &parsed.id) || parsed.id == 0 ||
      !ReadString(json, "basename", &parsed.basename) || parsed.basename.empty() ||
      !ReadString(json, "image_relative_path", &parsed.image_relative_path) || parsed.image_relative_path.empty() ||
      !ReadString(json, "captured_at_iso8601", &parsed.captured_at_iso8601) ||
      !ReadInteger(json, "captured_at_epoch_ms", &parsed.captured_at_epoch_ms) ||
      !ReadString(json, "timezone", &parsed.timezone) ||
      !ReadInteger(json, "width", &parsed.width) || parsed.width <= 0 ||
      !ReadInteger(json, "height", &parsed.height) || parsed.height <= 0 ||
      !ReadString(json, "encoding", &parsed.encoding) ||
      !ReadString(json, "image_topic", &parsed.image_topic) ||
      !ReadInteger(json, "exposure", &parsed.exposure) ||
      !ReadInteger(json, "gain", &parsed.gain) ||
      !ReadBool(json, "auto_exposure", &parsed.auto_exposure) ||
      !ReadInteger(json, "white_balance", &parsed.white_balance) ||
      !ReadBool(json, "auto_white_balance", &parsed.auto_white_balance) ||
      !ReadString(json, "note", &parsed.note) ||
      !ReadString(json, "pixel_checksum_fnv1a64", &parsed.pixel_checksum_fnv1a64) || parsed.pixel_checksum_fnv1a64.empty()) {
    SetError("capture record is missing or has an invalid required field", error);
    return false;
  }
  *r = parsed;
  if (error != nullptr) error->clear();
  return true;
}

std::string BuildManifestCsv(
    const std::vector<DatasetCaptureRecord>& records) {
  std::ostringstream out;
  out << "id,state,basename,image_relative_path,captured_at_iso8601,exposure,gain,auto_exposure,white_balance,auto_white_balance,note,pixel_checksum_fnv1a64\n";
  for (const auto& r : records) {
    out << r.id << ",active," << CsvField(r.basename) << ','
        << CsvField(r.image_relative_path) << ','
        << CsvField(r.captured_at_iso8601) << ',' << r.exposure << ','
        << r.gain << ',' << (r.auto_exposure ? "true" : "false") << ','
        << r.white_balance << ','
        << (r.auto_white_balance ? "true" : "false") << ','
        << CsvField(r.note) << ',' << CsvField(r.pixel_checksum_fnv1a64)
        << '\n';
  }
  return out.str();
}

std::string Fnv1a64Pixels(const cv::Mat& image) {
  std::uint64_t hash = 14695981039346656037ULL;
  const std::int32_t shape[] = {image.rows, image.cols, image.type()};
  HashBytes(&hash, shape, sizeof(shape));
  const std::size_t row_bytes =
      static_cast<std::size_t>(image.cols) * image.elemSize();
  for (int row = 0; row < image.rows; ++row) {
    HashBytes(&hash, image.ptr(row), row_bytes);
  }
  std::ostringstream out;
  out << std::hex << std::setw(16) << std::setfill('0') << hash;
  return out.str();
}

}  // namespace letbe

