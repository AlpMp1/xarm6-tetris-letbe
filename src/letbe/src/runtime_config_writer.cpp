#include "letbe/runtime_config_writer.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <map>
#include <optional>
#include <sstream>
#include <string>

namespace letbe {
namespace runtime_config_writer {
namespace {

std::string TrimAscii(const std::string& text) {
  std::size_t first = 0;
  while (first < text.size() &&
         std::isspace(static_cast<unsigned char>(text[first])) != 0) {
    ++first;
  }
  std::size_t last = text.size();
  while (last > first &&
         std::isspace(static_cast<unsigned char>(text[last - 1])) != 0) {
    --last;
  }
  return text.substr(first, last - first);
}

std::size_t IndentWidth(const std::string& line) {
  std::size_t count = 0;
  while (count < line.size() && line[count] == ' ') {
    ++count;
  }
  return count;
}

std::vector<std::string> SplitPath(const std::string& path) {
  std::vector<std::string> parts;
  std::size_t start = 0;
  while (start <= path.size()) {
    const std::size_t slash = path.find('/', start);
    const std::string part =
        path.substr(start, slash == std::string::npos ? std::string::npos
                                                      : slash - start);
    if (!part.empty()) {
      parts.push_back(part);
    }
    if (slash == std::string::npos) {
      break;
    }
    start = slash + 1;
  }
  return parts;
}

std::string EscapeString(const std::string& text) {
  std::ostringstream out;
  for (const char c : text) {
    if (c == '\\' || c == '"') {
      out << '\\';
    }
    out << c;
  }
  return out.str();
}

std::string FormatDouble(double value, bool force_decimal) {
  // Find the shortest significant-digit representation that round-trips to
  // the original double. Fixed decimal places silently turn valid small
  // values into zero and make persisted YAML disagree with the already-
  // committed in-memory configuration. Avoid relying on floating-point
  // std::to_chars because its availability varies across deployed libstdc++
  // toolchains even when the project requests a modern C++ language mode.
  std::string text;
  for (int precision = 1;
       precision <= std::numeric_limits<double>::max_digits10; ++precision) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::defaultfloat
        << std::setprecision(precision) << value;
    const std::string candidate = out.str();

    std::istringstream input(candidate);
    input.imbue(std::locale::classic());
    double reloaded = 0.0;
    input >> reloaded;
    if (input && input.peek() == std::char_traits<char>::eof() &&
        reloaded == value) {
      text = candidate;
      break;
    }
  }
  if (text.empty()) {
    // max_digits10 is guaranteed to round-trip for finite doubles. Keep this
    // explicit fallback in case a platform stream implementation is unusual.
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::defaultfloat
        << std::setprecision(std::numeric_limits<double>::max_digits10)
        << value;
    text = out.str();
  }
  if (text == "-0") {
    text = "0";
  }
  // YAML 1.1 parsers used in the ROS/Python toolchain may treat `4e-13` as a
  // string, while `4.0e-13` is unambiguously a floating-point scalar. Keep the
  // shortest round-trip digits and make only the mantissa type-explicit.
  const std::size_t exponent = text.find_first_of("eE");
  if (exponent != std::string::npos &&
      text.substr(0, exponent).find('.') == std::string::npos) {
    text.insert(exponent, ".0");
  }
  if (force_decimal && text.find('.') == std::string::npos &&
      text.find('e') == std::string::npos &&
      text.find('E') == std::string::npos) {
    text += ".0";
  }
  return text;
}

bool ValidateValue(const std::string& path,
                   const ConfigValue& value,
                   std::string* error) {
  if ((path == "camera/color_exposure" || path == "camera/color_gain") &&
      (!std::isfinite(value.double_value) || value.double_value < 0.0)) {
    if (error != nullptr) {
      *error = "camera exposure and gain must be finite non-negative values";
    }
    return false;
  }
  if (path == "transfer_motion/preparation_ik_attempts" &&
      (value.int_value < 1 || value.int_value > 5)) {
    if (error != nullptr) {
      *error = "transfer_motion/preparation_ik_attempts must be in 1..5";
    }
    return false;
  }
  if (path == "transfer_motion/joint_speed_deg_s" &&
      (!std::isfinite(value.double_value) || value.double_value <= 0.0 ||
       value.double_value > 120.0)) {
    if (error != nullptr) {
      *error = "transfer_motion/joint_speed_deg_s must be in (0,120]";
    }
    return false;
  }
  if (path == "transfer_motion/blend_radius_mm" &&
      (!std::isfinite(value.double_value) || value.double_value < 0.0 ||
       value.double_value > 25.0)) {
    if (error != nullptr) {
      *error = "transfer_motion/blend_radius_mm must be in [0,25]";
    }
    return false;
  }
  if (path == "transfer_motion/max_j6_jump_deg" &&
      (!std::isfinite(value.double_value) || value.double_value <= 0.0 ||
       value.double_value > 180.0)) {
    if (error != nullptr) {
      *error = "transfer_motion/max_j6_jump_deg must be in (0,180]";
    }
    return false;
  }
  if (path == "vision/top_face_refine/method" &&
      value.string_value != "hsv" && value.string_value != "yolo") {
    if (error != nullptr) {
      *error = "vision/top_face_refine/method must be hsv or yolo";
    }
    return false;
  }
  if (path == "vision/top_face_refine/yolo/imgsz" &&
      (value.int_value < 32 || value.int_value > 2048)) {
    if (error != nullptr) {
      *error = "vision/top_face_refine/yolo/imgsz must be in 32..2048";
    }
    return false;
  }
  if (path == "vision/top_face_refine/yolo/conf" &&
      (!std::isfinite(value.double_value) || value.double_value <= 0.0 ||
       value.double_value > 1.0)) {
    if (error != nullptr) {
      *error = "vision/top_face_refine/yolo/conf must be in (0,1]";
    }
    return false;
  }
  if (value.type == ValueType::kDouble &&
      !std::isfinite(value.double_value)) {
    if (error != nullptr) {
      *error = "runtime config value must be finite: " + path;
    }
    return false;
  }
  if (value.type == ValueType::kDoubleArray &&
      std::any_of(value.double_array.begin(), value.double_array.end(),
                  [](double item) { return !std::isfinite(item); })) {
    if (error != nullptr) {
      *error = "runtime config array must contain only finite values: " + path;
    }
    return false;
  }
  return true;
}

std::string FormatValue(const ConfigValue& value) {
  std::ostringstream out;
  switch (value.type) {
    case ValueType::kBool:
      return value.bool_value ? "true" : "false";
    case ValueType::kInt:
      return std::to_string(value.int_value);
    case ValueType::kDouble:
      return FormatDouble(value.double_value, false);
    case ValueType::kString:
      return "\"" + EscapeString(value.string_value) + "\"";
    case ValueType::kDoubleArray:
      out << "[";
      for (std::size_t i = 0; i < value.double_array.size(); ++i) {
        if (i > 0) {
          out << ", ";
        }
        out << FormatDouble(value.double_array[i], true);
      }
      out << "]";
      return out.str();
    case ValueType::kStringArray:
      out << "[";
      for (std::size_t i = 0; i < value.string_array.size(); ++i) {
        if (i > 0) {
          out << ", ";
        }
        out << "\"" << EscapeString(value.string_array[i]) << "\"";
      }
      out << "]";
      return out.str();
  }
  return "";
}

bool ReadLines(const std::filesystem::path& path,
               std::vector<std::string>* lines,
               std::string* error) {
  if (lines == nullptr) {
    return false;
  }
  std::ifstream input(path);
  if (!input.is_open()) {
    if (error != nullptr) {
      *error = "failed to open config: " + path.string();
    }
    return false;
  }
  lines->clear();
  std::string line;
  while (std::getline(input, line)) {
    lines->push_back(line);
  }
  return true;
}

bool WriteLinesAtomic(const std::filesystem::path& path,
                      const std::vector<std::string>& lines,
                      std::string* error) {
  const std::filesystem::path tmp_path = path.string() + ".tmp";
  {
    std::ofstream output(tmp_path);
    if (!output.is_open()) {
      if (error != nullptr) {
        *error = "failed to open temp config: " + tmp_path.string();
      }
      return false;
    }
    for (const std::string& line : lines) {
      output << line << "\n";
    }
    output.flush();
    if (!output.good()) {
      if (error != nullptr) {
        *error = "failed while writing temp config: " + tmp_path.string();
      }
      return false;
    }
  }

  std::error_code ec;
  std::filesystem::rename(tmp_path, path, ec);
  if (ec) {
    if (error != nullptr) {
      *error = "failed to replace config: " + ec.message();
    }
    return false;
  }
  return true;
}

const std::map<std::string, ValueType>& AllowedTypes() {
  static const std::map<std::string, ValueType> kTypes = {
      {"camera/color_exposure", ValueType::kDouble},
      {"camera/color_gain", ValueType::kDouble},
      {"robot/connect_timeout_sec", ValueType::kDouble},
      {"robot/state_freshness_sec", ValueType::kDouble},
      {"vision/mirror_image", ValueType::kBool},
      {"vision/use_kmeans", ValueType::kBool},
      {"vision/kmeans_clusters", ValueType::kInt},
      {"vision/kmeans_attempts", ValueType::kInt},
      {"vision/erode_kernel_size", ValueType::kInt},
      {"vision/contour_min_area", ValueType::kDouble},
      {"vision/contour_max_area", ValueType::kDouble},
      {"vision/square_ratio_min", ValueType::kDouble},
      {"vision/square_ratio_max", ValueType::kDouble},
      {"vision/coded_ratio_min", ValueType::kDouble},
      {"vision/coded_ratio_max", ValueType::kDouble},
      {"vision/line_ratio_min", ValueType::kDouble},
      {"vision/line_ratio_max", ValueType::kDouble},
      {"vision/code_sample_margin_px", ValueType::kInt},
      {"vision/code_sample_min_on_ratio", ValueType::kDouble},
      {"vision/code_decode_repair_enabled", ValueType::kBool},
      {"vision/code_decode_max_hamming_distance", ValueType::kInt},
      {"vision/top_face_refine/enabled", ValueType::kBool},
      {"vision/top_face_refine/required", ValueType::kBool},
      {"vision/top_face_refine/method", ValueType::kString},
      {"vision/top_face_refine/roi_expand_px", ValueType::kInt},
      {"vision/top_face_refine/highlight_v_max", ValueType::kInt},
      {"vision/top_face_refine/hist_h_bins", ValueType::kInt},
      {"vision/top_face_refine/hist_s_bins", ValueType::kInt},
      {"vision/top_face_refine/min_peak_pixels", ValueType::kInt},
      {"vision/top_face_refine/red_h_radius", ValueType::kInt},
      {"vision/top_face_refine/red_s_radius", ValueType::kInt},
      {"vision/top_face_refine/default_h_radius", ValueType::kInt},
      {"vision/top_face_refine/default_s_radius", ValueType::kInt},
      {"vision/top_face_refine/v_lower_radius", ValueType::kInt},
      {"vision/top_face_refine/v_upper_radius", ValueType::kInt},
      {"vision/top_face_refine/close_kernel", ValueType::kInt},
      {"vision/top_face_refine/open_kernel", ValueType::kInt},
      {"vision/top_face_refine/min_candidate_pixels", ValueType::kInt},
      {"vision/top_face_refine/min_peak_ratio", ValueType::kDouble},
      {"vision/top_face_refine/min_largest_component_ratio", ValueType::kDouble},
      {"vision/top_face_refine/max_second_component_ratio", ValueType::kDouble},
      {"vision/top_face_refine/max_center_shift_short_side_ratio", ValueType::kDouble},
      {"vision/top_face_refine/square_area_ratio_min", ValueType::kDouble},
      {"vision/top_face_refine/square_area_ratio_max", ValueType::kDouble},
      {"vision/top_face_refine/coded_area_ratio_min", ValueType::kDouble},
      {"vision/top_face_refine/coded_area_ratio_max", ValueType::kDouble},
      {"vision/top_face_refine/coded_shape_ratio_min", ValueType::kDouble},
      {"vision/top_face_refine/coded_shape_ratio_max", ValueType::kDouble},
      {"vision/top_face_refine/line_area_ratio_min", ValueType::kDouble},
      {"vision/top_face_refine/line_area_ratio_max", ValueType::kDouble},
      {"vision/top_face_refine/yolo/model_path", ValueType::kString},
      {"vision/top_face_refine/yolo/service_name", ValueType::kString},
      {"vision/top_face_refine/yolo/imgsz", ValueType::kInt},
      {"vision/top_face_refine/yolo/conf", ValueType::kDouble},
      {"vision/top_face_refine/yolo/roi_expand_px", ValueType::kInt},
      {"vision/top_face_refine/yolo/fallback_to_hsv", ValueType::kBool},
      {"vision/expected_total_targets", ValueType::kInt},
      {"vision/save_debug_images", ValueType::kBool},
      {"execution/use_visual_tray", ValueType::kBool},
      {"execution/use_manual_tray_corners", ValueType::kBool},
      {"execution/manual_tray_tl", ValueType::kDoubleArray},
      {"execution/manual_tray_tr", ValueType::kDoubleArray},
      {"execution/manual_tray_bl", ValueType::kDoubleArray},
      {"execution/manual_tray_br", ValueType::kDoubleArray},
      {"execution/standby_pose", ValueType::kDoubleArray},
      {"execution/prepare_mvacc", ValueType::kDouble},
      {"execution/prepare_mvvelo", ValueType::kDouble},
      {"execution/prepare_mvtime", ValueType::kDouble},
      {"execution/prepare_mvradii", ValueType::kDouble},
      {"execution/task_entry_mode", ValueType::kString},
      {"execution/advanced_expected_total", ValueType::kInt},
      {"execution/advanced_color_order", ValueType::kStringArray},
      {"execution/pick_x_offset_mm/yellow", ValueType::kDouble},
      {"execution/pick_x_offset_mm/purple", ValueType::kDouble},
      {"execution/pick_x_offset_mm/green", ValueType::kDouble},
      {"execution/pick_x_offset_mm/blue", ValueType::kDouble},
      {"execution/pick_x_offset_mm/orange", ValueType::kDouble},
      {"execution/pick_x_offset_mm/brown", ValueType::kDouble},
      {"execution/pick_x_offset_mm/red", ValueType::kDouble},
      {"move_service/up_height_mm", ValueType::kDouble},
      {"move_service/approach_height_delta_mm", ValueType::kDouble},
      {"move_service/move_mvacc", ValueType::kDouble},
      {"move_service/move_mvvelo", ValueType::kDouble},
      {"move_service/move_mvtime", ValueType::kDouble},
      {"move_service/move_mvradii", ValueType::kDouble},
      {"move_service/suction_enabled", ValueType::kBool},
      {"move_service/suction_on_delay_sec", ValueType::kDouble},
      {"move_service/suction_settle_sec", ValueType::kDouble},
      {"move_service/suction_off_delay_sec", ValueType::kDouble},
      {"move_service/release_settle_sec", ValueType::kDouble},
      {"move_service/place_release_above_enabled", ValueType::kBool},
      {"move_service/place_release_above_delta_mm", ValueType::kDouble},
      {"move_service/place_release_above_dwell_sec", ValueType::kDouble},
      {"move_service/feedback_timeout_sec", ValueType::kDouble},
      {"move_service/pipelined_execution_enabled", ValueType::kBool},
      {"move_service/pick_z_model/coefficients[last]", ValueType::kDouble},
      {"move_service/place_z_model/coefficients[last]", ValueType::kDouble},
      {"path_optimization/enabled", ValueType::kBool},
      {"path_optimization/mode", ValueType::kString},
      {"path_optimization/translation_weight", ValueType::kDouble},
      {"path_optimization/rotation_weight", ValueType::kDouble},
      {"path_optimization/translation_norm_mm", ValueType::kDouble},
      {"path_optimization/rotation_norm_rad", ValueType::kDouble},
      {"transfer_motion/enabled", ValueType::kBool},
      {"transfer_motion/preparation_ik_attempts", ValueType::kInt},
      {"transfer_motion/joint_speed_deg_s", ValueType::kDouble},
      {"transfer_motion/joint_acc_deg_s2", ValueType::kDouble},
      {"transfer_motion/blend_radius_mm", ValueType::kDouble},
      {"transfer_motion/timeout_sec", ValueType::kDouble},
      {"transfer_motion/max_other_joint_jump_deg", ValueType::kDouble},
      {"transfer_motion/max_j6_jump_deg", ValueType::kDouble},
      {"required_strategy/mode", ValueType::kString},
      {"required_strategy/precomputed_plan_path", ValueType::kString},
      {"required_strategy/min_colors_per_row", ValueType::kInt},
      {"required_strategy/verify_precomputed_plan", ValueType::kBool},
      {"required_strategy/fallback_to_support_first", ValueType::kBool},
      {"advanced_strategy/mode", ValueType::kString},
      {"advanced_strategy/beam_width", ValueType::kInt},
      {"advanced_strategy/max_expand_per_state", ValueType::kInt},
      {"advanced_strategy/max_search_nodes", ValueType::kInt},
      {"advanced_strategy/max_search_time_sec", ValueType::kDouble},
      {"advanced_strategy/fallback_to_support_first", ValueType::kBool},
  };
  return kTypes;
}

bool FindKeyLine(const std::vector<std::string>& lines,
                 const std::vector<std::string>& parts,
                 std::size_t* index,
                 std::string* error) {
  if (index == nullptr || parts.empty()) {
    return false;
  }
  std::size_t begin = 0;
  std::size_t end = lines.size();
  std::size_t expected_indent = 0;
  for (std::size_t depth = 0; depth < parts.size(); ++depth) {
    const std::string& key = parts[depth];
    bool found = false;
    for (std::size_t i = begin; i < end; ++i) {
      const std::string trimmed = TrimAscii(lines[i]);
      if (trimmed.empty()) {
        continue;
      }
      const std::size_t indent = IndentWidth(lines[i]);
      if (indent == expected_indent &&
          (trimmed == key + ":" || trimmed.rfind(key + ":", 0) == 0)) {
        if (depth + 1 == parts.size()) {
          *index = i;
          return true;
        }
        begin = i + 1;
        end = lines.size();
        for (std::size_t j = i + 1; j < lines.size(); ++j) {
          const std::string next_trimmed = TrimAscii(lines[j]);
          if (next_trimmed.empty()) {
            continue;
          }
          if (IndentWidth(lines[j]) <= expected_indent) {
            end = j;
            break;
          }
        }
        expected_indent += 2;
        found = true;
        break;
      }
    }
    if (!found) {
      if (error != nullptr) {
        *error = "config path not found: " + key;
      }
      return false;
    }
  }
  return false;
}

bool ReplaceScalar(std::vector<std::string>* lines,
                   const std::string& path,
                   const ConfigValue& value,
                   std::string* error) {
  std::size_t index = 0;
  const std::vector<std::string> parts = SplitPath(path);
  if (!FindKeyLine(*lines, parts, &index, error)) {
    if (error != nullptr && error->find("config path not found") != std::string::npos) {
      *error = "config path not found: " + path;
    }
    return false;
  }
  const std::string indent(IndentWidth((*lines)[index]), ' ');
  (*lines)[index] = indent + parts.back() + ": " + FormatValue(value);
  return true;
}

bool ParseNumberArray(const std::string& text,
                      std::vector<double>* values,
                      std::string* error) {
  if (values == nullptr) {
    return false;
  }
  const std::size_t lb = text.find('[');
  const std::size_t rb = text.rfind(']');
  if (lb == std::string::npos || rb == std::string::npos || rb <= lb) {
    if (error != nullptr) {
      *error = "coefficients array is not inline";
    }
    return false;
  }
  values->clear();
  std::stringstream stream(text.substr(lb + 1, rb - lb - 1));
  std::string item;
  while (std::getline(stream, item, ',')) {
    try {
      const double value = std::stod(TrimAscii(item));
      if (!std::isfinite(value)) {
        if (error != nullptr) {
          *error = "coefficients array contains non-finite items";
        }
        return false;
      }
      values->push_back(value);
    } catch (const std::exception&) {
      if (error != nullptr) {
        *error = "coefficients array contains non-numeric items";
      }
      return false;
    }
  }
  return true;
}

bool ReplaceLastCoefficient(std::vector<std::string>* lines,
                            const std::string& path,
                            double value,
                            std::string* error) {
  std::string model_key;
  if (path == "move_service/pick_z_model/coefficients[last]") {
    model_key = "pick_z_model";
  } else if (path == "move_service/place_z_model/coefficients[last]") {
    model_key = "place_z_model";
  } else {
    if (error != nullptr) {
      *error = "unsupported runtime config path: " + path;
    }
    return false;
  }

  std::size_t index = 0;
  if (!FindKeyLine(*lines, {"move_service", model_key, "coefficients"},
                   &index, error)) {
    if (error != nullptr) {
      *error = "config path not found: " + path;
    }
    return false;
  }

  std::size_t array_index = index;
  std::string array_line = (*lines)[index];
  if (array_line.find('[') == std::string::npos) {
    if (index + 1 >= lines->size()) {
      if (error != nullptr) {
        *error = "coefficients array missing for " + path;
      }
      return false;
    }
    array_index = index + 1;
    array_line = (*lines)[array_index];
  }

  std::vector<double> values;
  if (!ParseNumberArray(array_line, &values, error) || values.empty()) {
    return false;
  }
  values.back() = value;

  std::ostringstream formatted;
  formatted << "[";
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i > 0) {
      formatted << ", ";
    }
    formatted << FormatDouble(values[i], true);
  }
  formatted << "]";

  const std::size_t lb = array_line.find('[');
  const std::size_t rb = array_line.rfind(']');
  (*lines)[array_index] =
      array_line.substr(0, lb) + formatted.str() + array_line.substr(rb + 1);
  return true;
}

}  // namespace

std::optional<ValueType> ValueTypeForPath(const std::string& path) {
  const auto& types = AllowedTypes();
  const auto it = types.find(path);
  if (it == types.end()) {
    return std::nullopt;
  }
  return it->second;
}

bool WriteRuntimeConfig(const std::filesystem::path& config_path,
                        const std::vector<ConfigPatch>& patches,
                        const std::string& backup_suffix,
                        ConfigWriteResult* result,
                        std::string* error) {
  std::vector<std::string> lines;
  if (!ReadLines(config_path, &lines, error)) {
    return false;
  }

  for (const ConfigPatch& patch : patches) {
    const std::optional<ValueType> expected = ValueTypeForPath(patch.path);
    if (!expected.has_value()) {
      if (error != nullptr) {
        *error = "unsupported runtime config path: " + patch.path;
      }
      return false;
    }
    if (*expected != patch.value.type) {
      if (error != nullptr) {
        *error = "runtime config value type mismatch: " + patch.path;
      }
      return false;
    }
    if (!ValidateValue(patch.path, patch.value, error)) {
      return false;
    }
  }

  for (const ConfigPatch& patch : patches) {
    if (patch.path == "move_service/pick_z_model/coefficients[last]" ||
        patch.path == "move_service/place_z_model/coefficients[last]") {
      if (!ReplaceLastCoefficient(&lines, patch.path, patch.value.double_value,
                                  error)) {
        return false;
      }
    } else if (!ReplaceScalar(&lines, patch.path, patch.value, error)) {
      return false;
    }
  }

  const std::string suffix = backup_suffix.empty() ? "backup" : backup_suffix;
  const std::filesystem::path backup_path =
      config_path.string() + ".bak." + suffix;
  std::error_code ec;
  std::filesystem::copy_file(config_path, backup_path,
                             std::filesystem::copy_options::overwrite_existing,
                             ec);
  if (ec) {
    if (error != nullptr) {
      *error = "failed to back up config: " + ec.message();
    }
    return false;
  }
  if (!WriteLinesAtomic(config_path, lines, error)) {
    return false;
  }

  if (result != nullptr) {
    result->backup_path = backup_path;
  }
  return true;
}

}  // namespace runtime_config_writer
}  // namespace letbe
