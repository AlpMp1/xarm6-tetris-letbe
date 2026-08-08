#include "letbe/runtime_config.h"

#include <xmlrpcpp/XmlRpcValue.h>

#include <algorithm>
#include <cmath>
#include <cctype>
#include <sstream>

namespace letbe {
namespace {

// XmlRpc parameters from rosparam may arrive as int or double depending on how the
// YAML literal was written. The loader deliberately accepts both so the operator
// does not need to care whether a value was entered as `1` or `1.0`.
bool XmlRpcToDouble(const XmlRpc::XmlRpcValue& value, double* out) {
  if (out == nullptr) {
    return false;
  }
  if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
    *out = static_cast<int>(value);
    return true;
  }
  if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
    *out = static_cast<double>(value);
    return true;
  }
  return false;
}

bool XmlRpcToString(const XmlRpc::XmlRpcValue& value, std::string* out) {
  if (out == nullptr || value.getType() != XmlRpc::XmlRpcValue::TypeString) {
    return false;
  }
  *out = static_cast<std::string>(value);
  return true;
}

std::string NormalizeMotionProfileName(std::string value) {
  for (char& c : value) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  if (value == "a" || value == "debug" || value == "existing" ||
      value == "precise") {
    return "debug";
  }
  if (value == "b" || value == "continuous" || value == "learning" ||
      value == "reference") {
    return "continuous";
  }
  return value;
}

std::string NormalizeTaskEntryMode(std::string value) {
  for (char& c : value) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  if (value == "required" || value == "normal" || value == "main" ||
      value == "basic") {
    return "required";
  }
  if (value == "advanced" || value == "advance" || value == "direct_advanced") {
    return "advanced";
  }
  return value;
}

std::string NormalizeAdvancedStrategyMode(std::string value) {
  for (char& c : value) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  if (value == "support" || value == "support_first" || value == "legacy") {
    return "support_first";
  }
  if (value == "row" || value == "row_fullness" || value == "full_rows") {
    return "row_fullness";
  }
  return value;
}

std::string NormalizeRequiredStrategyMode(std::string value) {
  for (char& c : value) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  if (value == "support" || value == "support_first" ||
      value == "legacy") {
    return "support_first";
  }
  if (value == "precomputed" || value == "color_diversity" ||
      value == "precomputed_color_diversity") {
    return "precomputed_color_diversity";
  }
  return value;
}

void ReadMotionPathProfile(ros::NodeHandle& nh,
                           const std::string& prefix,
                           MotionPathProfile* profile) {
  if (profile == nullptr) {
    return;
  }
  nh.param(prefix + "/pick_approach_mvradii",
           profile->pick_approach_mvradii,
           profile->pick_approach_mvradii);
  nh.param(prefix + "/pick_descend_mvradii",
           profile->pick_descend_mvradii,
           profile->pick_descend_mvradii);
  nh.param(prefix + "/pick_lift_mvradii",
           profile->pick_lift_mvradii,
           profile->pick_lift_mvradii);
  nh.param(prefix + "/place_approach_mvradii",
           profile->place_approach_mvradii,
           profile->place_approach_mvradii);
  nh.param(prefix + "/place_descend_mvradii",
           profile->place_descend_mvradii,
           profile->place_descend_mvradii);
  nh.param(prefix + "/place_lift_mvradii",
           profile->place_lift_mvradii,
           profile->place_lift_mvradii);
  nh.param(prefix + "/wait_at_pick_approach",
           profile->wait_at_pick_approach,
           profile->wait_at_pick_approach);
  nh.param(prefix + "/wait_at_pick_lift",
           profile->wait_at_pick_lift,
           profile->wait_at_pick_lift);
  nh.param(prefix + "/wait_at_place_approach",
           profile->wait_at_place_approach,
           profile->wait_at_place_approach);
  nh.param(prefix + "/wait_at_place_lift",
           profile->wait_at_place_lift,
           profile->wait_at_place_lift);
}

template <size_t N>
bool ReadOptionalDoubleArray(ros::NodeHandle& nh,
                             const std::string& key,
                             std::array<double, N>* output,
                             std::string* error) {
  if (output == nullptr) {
    return false;
  }
  if (!nh.hasParam(key)) {
    return true;
  }
  XmlRpc::XmlRpcValue value;
  if (!nh.getParam(key, value)) {
    if (error != nullptr) {
      *error = "failed to read param: " + key;
    }
    return false;
  }
  if (value.getType() != XmlRpc::XmlRpcValue::TypeArray ||
      value.size() != static_cast<int>(N)) {
    if (error != nullptr) {
      std::ostringstream oss;
      oss << "param " << key << " must be an array of size " << N;
      *error = oss.str();
    }
    return false;
  }
  for (int i = 0; i < value.size(); ++i) {
    double number = 0.0;
    if (!XmlRpcToDouble(value[i], &number)) {
      if (error != nullptr) {
        *error = "param " + key + " contains non-numeric items";
      }
      return false;
    }
    (*output)[static_cast<size_t>(i)] = number;
  }
  return true;
}

bool ReadOptionalFloatVector(ros::NodeHandle& nh,
                             const std::string& key,
                             size_t expected_size,
                             std::vector<float>* output,
                             std::string* error) {
  if (output == nullptr) {
    return false;
  }
  if (!nh.hasParam(key)) {
    return true;
  }
  XmlRpc::XmlRpcValue value;
  if (!nh.getParam(key, value)) {
    if (error != nullptr) {
      *error = "failed to read param: " + key;
    }
    return false;
  }
  if (value.getType() != XmlRpc::XmlRpcValue::TypeArray ||
      value.size() != static_cast<int>(expected_size)) {
    if (error != nullptr) {
      std::ostringstream oss;
      oss << "param " << key << " must be an array of size " << expected_size;
      *error = oss.str();
    }
    return false;
  }
  output->clear();
  output->reserve(expected_size);
  for (int i = 0; i < value.size(); ++i) {
    double number = 0.0;
    if (!XmlRpcToDouble(value[i], &number)) {
      if (error != nullptr) {
        *error = "param " + key + " contains non-numeric items";
      }
      return false;
    }
    output->push_back(static_cast<float>(number));
  }
  return true;
}

bool ReadOptionalStringVector(ros::NodeHandle& nh,
                              const std::string& key,
                              std::vector<std::string>* output,
                              std::string* error) {
  if (output == nullptr) {
    return false;
  }
  if (!nh.hasParam(key)) {
    return true;
  }
  XmlRpc::XmlRpcValue value;
  if (!nh.getParam(key, value)) {
    if (error != nullptr) {
      *error = "failed to read param: " + key;
    }
    return false;
  }
  if (value.getType() != XmlRpc::XmlRpcValue::TypeArray) {
    if (error != nullptr) {
      *error = "param " + key + " must be a string array";
    }
    return false;
  }
  output->clear();
  output->reserve(static_cast<size_t>(value.size()));
  for (int i = 0; i < value.size(); ++i) {
    std::string text;
    if (!XmlRpcToString(value[i], &text)) {
      if (error != nullptr) {
        *error = "param " + key + " contains non-string items";
      }
      return false;
    }
    output->push_back(text);
  }
  return true;
}

bool ReadOptionalStructDouble(const XmlRpc::XmlRpcValue& value,
                              const std::string& field,
                              double* output,
                              const std::string& key,
                              std::string* error) {
  if (output == nullptr || !value.hasMember(field)) {
    return true;
  }
  if (!XmlRpcToDouble(value[field], output)) {
    if (error != nullptr) {
      *error = key + "." + field + " must be numeric";
    }
    return false;
  }
  return true;
}

bool ReadStepPlaceCompensationValue(const XmlRpc::XmlRpcValue& value,
                                    int expected_step,
                                    StepPlaceCompensation* output,
                                    const std::string& key,
                                    std::string* error) {
  if (output == nullptr) {
    return false;
  }
  *output = StepPlaceCompensation{};

  if (value.getType() == XmlRpc::XmlRpcValue::TypeArray) {
    if (value.size() != 3) {
      if (error != nullptr) {
        *error = key + " array form must be [x_mm, y_mm, yaw_deg]";
      }
      return false;
    }
    if (!XmlRpcToDouble(value[0], &output->x_mm) ||
        !XmlRpcToDouble(value[1], &output->y_mm) ||
        !XmlRpcToDouble(value[2], &output->yaw_deg)) {
      if (error != nullptr) {
        *error = key + " array form contains non-numeric items";
      }
      return false;
    }
    return true;
  }

  if (value.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
    if (error != nullptr) {
      *error = key + " must be a map {step,x_mm,y_mm,yaw_deg} or array [x_mm,y_mm,yaw_deg]";
    }
    return false;
  }

  if (value.hasMember("step")) {
    double step_value = 0.0;
    if (!XmlRpcToDouble(value["step"], &step_value) ||
        std::abs(step_value - static_cast<double>(expected_step)) > 1e-6) {
      if (error != nullptr) {
        std::ostringstream oss;
        oss << key << ".step must be " << expected_step;
        *error = oss.str();
      }
      return false;
    }
  }

  if (!ReadOptionalStructDouble(value, "x_mm", &output->x_mm, key, error) ||
      !ReadOptionalStructDouble(value, "y_mm", &output->y_mm, key, error)) {
    return false;
  }

  if (value.hasMember("yaw_deg")) {
    if (!ReadOptionalStructDouble(value, "yaw_deg", &output->yaw_deg, key, error)) {
      return false;
    }
  } else if (value.hasMember("angle_deg")) {
    if (!ReadOptionalStructDouble(value, "angle_deg", &output->yaw_deg, key, error)) {
      return false;
    }
  }
  return true;
}

bool ReadOptionalStepPlaceCompensations(
    ros::NodeHandle& nh,
    const std::string& key,
    int expected_size,
    std::vector<StepPlaceCompensation>* output,
    std::string* error) {
  if (output == nullptr) {
    return false;
  }
  if (!nh.hasParam(key)) {
    return true;
  }
  output->assign(static_cast<size_t>(std::max(0, expected_size)),
                 StepPlaceCompensation{});
  XmlRpc::XmlRpcValue value;
  if (!nh.getParam(key, value)) {
    if (error != nullptr) {
      *error = "failed to read param: " + key;
    }
    return false;
  }
  if (value.getType() != XmlRpc::XmlRpcValue::TypeArray ||
      value.size() != expected_size) {
    if (error != nullptr) {
      std::ostringstream oss;
      oss << "param " << key << " must be an array of size " << expected_size;
      *error = oss.str();
    }
    return false;
  }
  output->clear();
  output->reserve(static_cast<size_t>(expected_size));
  for (int i = 0; i < value.size(); ++i) {
    StepPlaceCompensation item;
    std::ostringstream item_key;
    item_key << key << "[" << i << "]";
    if (!ReadStepPlaceCompensationValue(value[i], i + 1, &item,
                                        item_key.str(), error)) {
      return false;
    }
    output->push_back(item);
  }
  return true;
}

bool ParsePlanarTransformType(const std::string& text,
                              PlanarTransformType* type) {
  if (type == nullptr) {
    return false;
  }
  if (text == "affine") {
    *type = PlanarTransformType::kAffine;
    return true;
  }
  if (text == "homography" || text == "perspective") {
    *type = PlanarTransformType::kHomography;
    return true;
  }
  return false;
}

bool ParseHeightModelType(const std::string& text, HeightModelType* type) {
  if (type == nullptr) {
    return false;
  }
  if (text == "plane" || text == "linear") {
    *type = HeightModelType::kPlane;
    return true;
  }
  if (text == "quadratic" || text == "quad") {
    *type = HeightModelType::kQuadratic;
    return true;
  }
  return false;
}

bool ParseReferencePointMode(const std::string& text, ReferencePointMode* mode) {
  if (mode == nullptr) {
    return false;
  }
  std::string normalized = text;
  for (char& c : normalized) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  if (normalized == "legacy" || normalized == "old" ||
      normalized == "anchor") {
    *mode = ReferencePointMode::kLegacy;
    return true;
  }
  if (normalized == "stable" || normalized == "center" ||
      normalized == "centroid") {
    *mode = ReferencePointMode::kStable;
    return true;
  }
  return false;
}

bool ReadCoefficientSequence(const XmlRpc::XmlRpcValue& value,
                             int expected_size,
                             std::array<double, 9>* coefficients,
                             const std::string& key,
                             std::string* error) {
  if (coefficients == nullptr) {
    return false;
  }
  if (value.getType() != XmlRpc::XmlRpcValue::TypeArray ||
      value.size() != expected_size) {
    if (error != nullptr) {
      std::ostringstream oss;
      oss << "param " << key << " must be an array of size " << expected_size;
      *error = oss.str();
    }
    return false;
  }

  coefficients->fill(0.0);
  for (int i = 0; i < value.size(); ++i) {
    double number = 0.0;
    if (!XmlRpcToDouble(value[i], &number)) {
      if (error != nullptr) {
        *error = "param " + key + " contains non-numeric coefficients";
      }
      return false;
    }
    (*coefficients)[static_cast<size_t>(i)] = number;
  }
  if (expected_size == 6) {
    (*coefficients)[8] = 1.0;
  }
  return true;
}

bool ReadPlanarTransformFromValue(const XmlRpc::XmlRpcValue& value,
                                  const std::string& key,
                                  PlanarTransform2D* transform,
                                  std::string* error) {
  if (transform == nullptr) {
    return false;
  }

  if (value.getType() == XmlRpc::XmlRpcValue::TypeArray) {
    // Backward compatibility:
    // - 6 coefficients -> affine
    // - 9 coefficients -> homography
    // This lets older configs keep working while newer configs can use the clearer
    // `{type, coefficients}` structure.
    if (value.size() == 6) {
      transform->type = PlanarTransformType::kAffine;
      return ReadCoefficientSequence(value, 6, &transform->coefficients, key, error);
    }
    if (value.size() == 9) {
      transform->type = PlanarTransformType::kHomography;
      return ReadCoefficientSequence(value, 9, &transform->coefficients, key, error);
    }
    if (error != nullptr) {
      *error = key + " legacy sequence must contain either 6 or 9 coefficients";
    }
    return false;
  }

  if (value.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
    if (error != nullptr) {
      *error = key + " must be either an array or a map with type/coefficients";
    }
    return false;
  }

  if (!value.hasMember("coefficients")) {
    if (error != nullptr) {
      *error = key + " is missing required field: coefficients";
    }
    return false;
  }

  PlanarTransformType parsed_type = PlanarTransformType::kAffine;
  if (value.hasMember("type")) {
    std::string type_text;
    if (!XmlRpcToString(value["type"], &type_text) ||
        !ParsePlanarTransformType(type_text, &parsed_type)) {
      if (error != nullptr) {
        *error = key + " has invalid type, expected affine/homography/perspective";
      }
      return false;
    }
  } else {
    const XmlRpc::XmlRpcValue& coefficients = value["coefficients"];
    if (coefficients.getType() != XmlRpc::XmlRpcValue::TypeArray) {
      if (error != nullptr) {
        *error = key + " coefficients must be an array";
      }
      return false;
    }
    if (coefficients.size() == 6) {
      parsed_type = PlanarTransformType::kAffine;
    } else if (coefficients.size() == 9) {
      parsed_type = PlanarTransformType::kHomography;
    } else {
      if (error != nullptr) {
        *error = key +
                 " missing type and coefficients size is neither 6 nor 9";
      }
      return false;
    }
  }

  transform->type = parsed_type;
  const int expected_size = parsed_type == PlanarTransformType::kAffine ? 6 : 9;
  if (!ReadCoefficientSequence(value["coefficients"], expected_size,
                               &transform->coefficients, key + ".coefficients",
                               error)) {
    return false;
  }

  if (transform->type == PlanarTransformType::kHomography &&
      std::abs(transform->coefficients[8]) < 1e-12) {
    if (error != nullptr) {
      *error = key + " homography h22 is too close to zero";
    }
    return false;
  }

  return true;
}

bool ReadOptionalPlanarTransform(ros::NodeHandle& nh,
                                 const std::string& key,
                                 const std::string& legacy_key,
                                 PlanarTransform2D* transform,
                                 std::string* error) {
  if (transform == nullptr) {
    return false;
  }

  XmlRpc::XmlRpcValue value;
  if (nh.hasParam(key)) {
    if (!nh.getParam(key, value)) {
      if (error != nullptr) {
        *error = "failed to read param: " + key;
      }
      return false;
    }
    return ReadPlanarTransformFromValue(value, key, transform, error);
  }

  if (!legacy_key.empty() && nh.hasParam(legacy_key)) {
    if (!nh.getParam(legacy_key, value)) {
      if (error != nullptr) {
        *error = "failed to read legacy param: " + legacy_key;
      }
      return false;
    }
    return ReadPlanarTransformFromValue(value, legacy_key, transform, error);
  }

  return true;
}

bool ReadHeightModelCoefficients(const XmlRpc::XmlRpcValue& value,
                                 int expected_size,
                                 std::array<double, 6>* coefficients,
                                 const std::string& key,
                                 std::string* error) {
  if (coefficients == nullptr) {
    return false;
  }
  if (value.getType() != XmlRpc::XmlRpcValue::TypeArray ||
      value.size() != expected_size) {
    if (error != nullptr) {
      std::ostringstream oss;
      oss << "param " << key << " must be an array of size " << expected_size;
      *error = oss.str();
    }
    return false;
  }

  coefficients->fill(0.0);
  for (int i = 0; i < value.size(); ++i) {
    double number = 0.0;
    if (!XmlRpcToDouble(value[i], &number)) {
      if (error != nullptr) {
        *error = "param " + key + " contains non-numeric coefficients";
      }
      return false;
    }
    (*coefficients)[static_cast<size_t>(i)] = number;
  }
  return true;
}

bool ReadHeightModelFromValue(const XmlRpc::XmlRpcValue& value,
                              const std::string& key,
                              HeightModel2D* model,
                              std::string* error) {
  if (model == nullptr) {
    return false;
  }

  if (value.getType() == XmlRpc::XmlRpcValue::TypeArray) {
    if (value.size() == 3) {
      model->type = HeightModelType::kPlane;
      return ReadHeightModelCoefficients(value, 3, &model->coefficients, key, error);
    }
    if (value.size() == 6) {
      model->type = HeightModelType::kQuadratic;
      return ReadHeightModelCoefficients(value, 6, &model->coefficients, key, error);
    }
    if (error != nullptr) {
      *error = key + " must contain 3 plane coefficients or 6 quadratic coefficients";
    }
    return false;
  }

  if (value.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
      !value.hasMember("coefficients")) {
    if (error != nullptr) {
      *error = key + " must be either an array or a map with type/coefficients";
    }
    return false;
  }

  HeightModelType parsed_type = HeightModelType::kPlane;
  if (value.hasMember("type")) {
    std::string type_text;
    if (!XmlRpcToString(value["type"], &type_text) ||
        !ParseHeightModelType(type_text, &parsed_type)) {
      if (error != nullptr) {
        *error = key + " has invalid type, expected plane/quadratic";
      }
      return false;
    }
  } else if (value["coefficients"].getType() == XmlRpc::XmlRpcValue::TypeArray &&
             value["coefficients"].size() == 6) {
    parsed_type = HeightModelType::kQuadratic;
  }

  model->type = parsed_type;
  const int expected_size = parsed_type == HeightModelType::kPlane ? 3 : 6;
  return ReadHeightModelCoefficients(value["coefficients"], expected_size,
                                     &model->coefficients,
                                     key + ".coefficients", error);
}

bool ReadOptionalHeightModel(ros::NodeHandle& nh,
                             const std::string& key,
                             HeightModel2D* model,
                             std::string* error) {
  if (model == nullptr || !nh.hasParam(key)) {
    return true;
  }
  XmlRpc::XmlRpcValue value;
  if (!nh.getParam(key, value)) {
    if (error != nullptr) {
      *error = "failed to read param: " + key;
    }
    return false;
  }
  return ReadHeightModelFromValue(value, key, model, error);
}

}  // namespace

bool ValidateTopFaceRefineConfig(const TopFaceRefineConfig& config,
                                 std::string* error) {
  if (error != nullptr) {
    error->clear();
  }
  const auto fail = [&](const std::string& message) {
    if (error != nullptr) {
      *error = message;
    }
    return false;
  };

  if (config.roi_expand_px < 0 ||
      config.roi_expand_px > kMaxTopFaceRoiExpandPx) {
    return fail("vision/top_face_refine/roi_expand_px must be in 0.." +
                std::to_string(kMaxTopFaceRoiExpandPx));
  }
  if (config.highlight_v_max < 1 || config.highlight_v_max > 255) {
    return fail("vision/top_face_refine/highlight_v_max must be 1..255");
  }
  if (config.hist_h_bins < 1 || config.hist_h_bins > 180) {
    return fail("vision/top_face_refine/hist_h_bins must be in 1..180");
  }
  if (config.hist_s_bins < 1 || config.hist_s_bins > 256) {
    return fail("vision/top_face_refine/hist_s_bins must be in 1..256");
  }
  if (config.default_h_radius < 0 || config.default_h_radius > 179) {
    return fail("vision/top_face_refine/default_h_radius must be 0..179");
  }
  if (config.red_h_radius < 0 || config.red_h_radius > 179) {
    return fail("vision/top_face_refine/red_h_radius must be 0..179");
  }
  if (config.default_s_radius < 0 || config.default_s_radius > 255) {
    return fail("vision/top_face_refine/default_s_radius must be 0..255");
  }
  if (config.red_s_radius < 0 || config.red_s_radius > 255) {
    return fail("vision/top_face_refine/red_s_radius must be 0..255");
  }
  if (config.v_lower_radius < 0 || config.v_lower_radius > 255) {
    return fail("vision/top_face_refine/v_lower_radius must be 0..255");
  }
  if (config.v_upper_radius < 0 || config.v_upper_radius > 255) {
    return fail("vision/top_face_refine/v_upper_radius must be 0..255");
  }
  if (config.close_kernel < 1 || config.close_kernel % 2 == 0) {
    return fail(
        "vision/top_face_refine/close_kernel must be a positive odd integer");
  }
  if (config.open_kernel < 1 || config.open_kernel % 2 == 0) {
    return fail(
        "vision/top_face_refine/open_kernel must be a positive odd integer");
  }
  if (config.min_candidate_pixels < 1) {
    return fail("vision/top_face_refine/min_candidate_pixels must be positive");
  }
  if (config.min_peak_pixels < 1) {
    return fail("vision/top_face_refine/min_peak_pixels must be positive");
  }

  if (!std::isfinite(config.min_peak_ratio) || config.min_peak_ratio < 0.0 ||
      config.min_peak_ratio > 1.0) {
    return fail("vision/top_face_refine/min_peak_ratio must be finite and in [0,1]");
  }
  if (!std::isfinite(config.min_largest_component_ratio) ||
      config.min_largest_component_ratio < 0.0 ||
      config.min_largest_component_ratio > 1.0) {
    return fail(
        "vision/top_face_refine/min_largest_component_ratio must be finite and in [0,1]");
  }
  if (!std::isfinite(config.max_second_component_ratio) ||
      config.max_second_component_ratio < 0.0 ||
      config.max_second_component_ratio > 1.0) {
    return fail(
        "vision/top_face_refine/max_second_component_ratio must be finite and in [0,1]");
  }
  if (!std::isfinite(config.max_center_shift_short_side_ratio) ||
      config.max_center_shift_short_side_ratio <= 0.0) {
    return fail(
        "vision/top_face_refine/max_center_shift_short_side_ratio must be finite and > 0");
  }

  if (!std::isfinite(config.square_area_ratio_min) ||
      config.square_area_ratio_min <= 0.0) {
    return fail(
        "vision/top_face_refine/square_area_ratio_min must be finite and > 0");
  }
  if (!std::isfinite(config.square_area_ratio_max)) {
    return fail(
        "vision/top_face_refine/square_area_ratio_max must be finite");
  }
  if (config.square_area_ratio_min > config.square_area_ratio_max) {
    return fail(
        "vision/top_face_refine/square_area_ratio_min must be <= square_area_ratio_max");
  }
  if (!std::isfinite(config.coded_area_ratio_min) ||
      config.coded_area_ratio_min <= 0.0) {
    return fail(
        "vision/top_face_refine/coded_area_ratio_min must be finite and > 0");
  }
  if (!std::isfinite(config.coded_area_ratio_max)) {
    return fail("vision/top_face_refine/coded_area_ratio_max must be finite");
  }
  if (config.coded_area_ratio_min > config.coded_area_ratio_max) {
    return fail(
        "vision/top_face_refine/coded_area_ratio_min must be <= coded_area_ratio_max");
  }
  if (!std::isfinite(config.coded_shape_ratio_min) ||
      config.coded_shape_ratio_min <= 0.0) {
    return fail(
        "vision/top_face_refine/coded_shape_ratio_min must be finite and > 0");
  }
  if (!std::isfinite(config.coded_shape_ratio_max)) {
    return fail(
        "vision/top_face_refine/coded_shape_ratio_max must be finite");
  }
  if (config.coded_shape_ratio_min > config.coded_shape_ratio_max) {
    return fail(
        "vision/top_face_refine/coded_shape_ratio_min must be <= coded_shape_ratio_max");
  }
  if (!std::isfinite(config.line_area_ratio_min) ||
      config.line_area_ratio_min <= 0.0) {
    return fail(
        "vision/top_face_refine/line_area_ratio_min must be finite and > 0");
  }
  if (!std::isfinite(config.line_area_ratio_max)) {
    return fail("vision/top_face_refine/line_area_ratio_max must be finite");
  }
  if (config.line_area_ratio_min > config.line_area_ratio_max) {
    return fail(
        "vision/top_face_refine/line_area_ratio_min must be <= line_area_ratio_max");
  }

  return true;
}

bool ValidateRuntimeConfig(const AppConfig& config, std::string* error) {
  if (error != nullptr) {
    error->clear();
  }
  const auto fail = [&](const std::string& path,
                        const std::string& requirement) {
    if (error != nullptr) {
      *error = path + " " + requirement;
    }
    return false;
  };
  const auto finite = [&](double value, const std::string& path) {
    return std::isfinite(value) || fail(path, "must be finite");
  };
  const auto non_negative = [&](double value, const std::string& path) {
    return finite(value, path) &&
           (value >= 0.0 || fail(path, "must be >= 0"));
  };
  const auto positive = [&](double value, const std::string& path) {
    return finite(value, path) &&
           (value > 0.0 || fail(path, "must be > 0"));
  };
  const auto positive_ordered = [&](double minimum,
                                    double maximum,
                                    const std::string& minimum_path,
                                    const std::string& maximum_path) {
    return positive(minimum, minimum_path) &&
           positive(maximum, maximum_path) &&
           (minimum <= maximum ||
            fail(minimum_path, "must be <= " + maximum_path));
  };

  if (!non_negative(config.camera.color_exposure, "camera/color_exposure") ||
      !non_negative(config.camera.color_gain, "camera/color_gain")) {
    return false;
  }
  if (!positive(config.robot.connect_timeout_sec,
                "robot/connect_timeout_sec") ||
      !positive(config.robot.state_freshness_sec,
                "robot/state_freshness_sec")) {
    return false;
  }

  const VisionConfig& vision = config.vision;
  if (vision.kmeans_clusters < 1) {
    return fail("vision/kmeans_clusters", "must be positive");
  }
  if (vision.kmeans_attempts < 1) {
    return fail("vision/kmeans_attempts", "must be positive");
  }
  if (vision.erode_kernel_size < 0) {
    return fail("vision/erode_kernel_size", "must be >= 0");
  }
  if (!non_negative(vision.contour_min_area, "vision/contour_min_area") ||
      !positive(vision.contour_max_area, "vision/contour_max_area")) {
    return false;
  }
  if (vision.contour_min_area > vision.contour_max_area) {
    return fail("vision/contour_min_area",
                "must be <= vision/contour_max_area");
  }
  if (!positive_ordered(vision.square_ratio_min, vision.square_ratio_max,
                        "vision/square_ratio_min",
                        "vision/square_ratio_max") ||
      !positive_ordered(vision.coded_ratio_min, vision.coded_ratio_max,
                        "vision/coded_ratio_min",
                        "vision/coded_ratio_max") ||
      !positive_ordered(vision.line_ratio_min, vision.line_ratio_max,
                        "vision/line_ratio_min",
                        "vision/line_ratio_max")) {
    return false;
  }
  if (vision.code_sample_margin_px < 0 ||
      vision.code_sample_margin_px > 49) {
    return fail("vision/code_sample_margin_px", "must be in 0..49");
  }
  if (!finite(vision.code_sample_min_on_ratio,
              "vision/code_sample_min_on_ratio") ||
      vision.code_sample_min_on_ratio < 0.0 ||
      vision.code_sample_min_on_ratio > 1.0) {
    return fail("vision/code_sample_min_on_ratio",
                "must be finite and in [0,1]");
  }
  if (vision.code_decode_max_hamming_distance < 0 ||
      vision.code_decode_max_hamming_distance > 6) {
    return fail("vision/code_decode_max_hamming_distance", "must be in 0..6");
  }
  if (vision.expected_total_targets < 1 ||
      vision.expected_total_targets > 35) {
    return fail("vision/expected_total_targets", "must be in 1..35");
  }
  if (!ValidateTopFaceRefineConfig(vision.top_face_refine, error)) {
    return false;
  }

  const ExecutionConfig& execution = config.execution;
  if (execution.standby_pose.size() != 6u) {
    return fail("execution/standby_pose", "must contain 6 values");
  }
  for (const float value : execution.standby_pose) {
    if (!std::isfinite(value)) {
      return fail("execution/standby_pose", "must contain only finite values");
    }
  }
  if (!positive(execution.prepare_mvacc, "execution/prepare_mvacc") ||
      !positive(execution.prepare_mvvelo, "execution/prepare_mvvelo") ||
      !non_negative(execution.prepare_mvtime, "execution/prepare_mvtime") ||
      !non_negative(execution.prepare_mvradii,
                    "execution/prepare_mvradii")) {
    return false;
  }
  if (execution.advanced_expected_total < 0 ||
      execution.advanced_expected_total > 35) {
    return fail("execution/advanced_expected_total", "must be in 0..35");
  }
  const std::array<double, 7> pick_offsets = {
      execution.yellow_pick_x_offset_mm,
      execution.purple_pick_x_offset_mm,
      execution.green_pick_x_offset_mm,
      execution.blue_pick_x_offset_mm,
      execution.orange_pick_x_offset_mm,
      execution.brown_pick_x_offset_mm,
      execution.red_pick_x_offset_mm,
  };
  const std::array<const char*, 7> pick_offset_paths = {
      "execution/pick_x_offset_mm/yellow",
      "execution/pick_x_offset_mm/purple",
      "execution/pick_x_offset_mm/green",
      "execution/pick_x_offset_mm/blue",
      "execution/pick_x_offset_mm/orange",
      "execution/pick_x_offset_mm/brown",
      "execution/pick_x_offset_mm/red",
  };
  for (std::size_t i = 0; i < pick_offsets.size(); ++i) {
    if (!finite(pick_offsets[i], pick_offset_paths[i])) {
      return false;
    }
  }

  const MoveServiceConfig& move = config.move_service;
  if (!non_negative(move.up_height_mm, "move_service/up_height_mm") ||
      !non_negative(move.approach_height_delta_mm,
                    "move_service/approach_height_delta_mm") ||
      !positive(move.move_mvacc, "move_service/move_mvacc") ||
      !positive(move.move_mvvelo, "move_service/move_mvvelo") ||
      !non_negative(move.move_mvtime, "move_service/move_mvtime") ||
      !non_negative(move.move_mvradii, "move_service/move_mvradii") ||
      !non_negative(move.suction_on_delay_sec,
                    "move_service/suction_on_delay_sec") ||
      !non_negative(move.suction_settle_sec,
                    "move_service/suction_settle_sec") ||
      !non_negative(move.suction_off_delay_sec,
                    "move_service/suction_off_delay_sec") ||
      !non_negative(move.release_settle_sec,
                    "move_service/release_settle_sec") ||
      !non_negative(move.place_release_above_delta_mm,
                    "move_service/place_release_above_delta_mm") ||
      !non_negative(move.place_release_above_dwell_sec,
                    "move_service/place_release_above_dwell_sec")) {
    return false;
  }
  const auto validate_height_model = [&](const HeightModel2D& model,
                                         const std::string& path) {
    const std::size_t count =
        model.type == HeightModelType::kQuadratic ? 6u : 3u;
    for (std::size_t i = 0; i < count; ++i) {
      if (!std::isfinite(model.coefficients[i])) {
        return fail(path, "must contain only finite coefficients");
      }
    }
    return true;
  };
  if (!validate_height_model(
          move.pick_z_model,
          "move_service/pick_z_model/coefficients[last]") ||
      !validate_height_model(
          move.place_z_model,
          "move_service/place_z_model/coefficients[last]")) {
    return false;
  }

  const PathOptimizationConfig& path = config.path_optimization;
  if (!non_negative(path.translation_weight,
                    "path_optimization/translation_weight") ||
      !non_negative(path.rotation_weight,
                    "path_optimization/rotation_weight") ||
      !positive(path.translation_norm_mm,
                "path_optimization/translation_norm_mm") ||
      !positive(path.rotation_norm_rad,
                "path_optimization/rotation_norm_rad")) {
    return false;
  }

  const YawContinuityConfig& yaw = config.yaw_continuity;
  if (!non_negative(yaw.j6_reset_threshold_rad,
                    "yaw_continuity/j6_reset_threshold_rad") ||
      !non_negative(yaw.j6_abort_threshold_rad,
                    "yaw_continuity/j6_abort_threshold_rad")) {
    return false;
  }
  if (yaw.j6_reset_threshold_rad > 0.0 &&
      yaw.j6_abort_threshold_rad > 0.0 &&
      yaw.j6_reset_threshold_rad >= yaw.j6_abort_threshold_rad) {
    return fail("yaw_continuity/j6_reset_threshold_rad",
                "must be less than yaw_continuity/j6_abort_threshold_rad");
  }

  const J6ControlConfig& j6 = config.j6_control;
  if (!finite(j6.center_deg, "j6_control/center_deg") ||
      !positive(j6.planning_limit_deg,
                "j6_control/planning_limit_deg") ||
      !positive(j6.hard_limit_deg, "j6_control/hard_limit_deg")) {
    return false;
  }
  if (j6.hard_limit_deg > 360.0) {
    return fail("j6_control/hard_limit_deg", "must be <= 360");
  }
  if (j6.planning_limit_deg >= j6.hard_limit_deg) {
    return fail("j6_control/planning_limit_deg",
                "must be less than j6_control/hard_limit_deg");
  }
  if (!positive(j6.prediction_margin_deg,
                "j6_control/prediction_margin_deg")) {
    return false;
  }
  if (j6.prediction_margin_deg >
      j6.hard_limit_deg - j6.planning_limit_deg) {
    return fail("j6_control/prediction_margin_deg",
                "must fit between the planning and hard limits");
  }
  if (!finite(j6.unwind_target_deg, "j6_control/unwind_target_deg")) {
    return false;
  }
  if (std::abs(j6.unwind_target_deg - j6.center_deg) >=
      j6.planning_limit_deg) {
    return fail("j6_control/unwind_target_deg",
                "must be strictly inside the planning range around center_deg");
  }
  if (!finite(j6.unwind_speed_deg_s,
              "j6_control/unwind_speed_deg_s")) {
    return false;
  }
  if (j6.unwind_speed_deg_s < 20.0 || j6.unwind_speed_deg_s > 120.0) {
    return fail("j6_control/unwind_speed_deg_s", "must be in [20,120]");
  }
  if (!positive(j6.unwind_acc_deg_s2,
                "j6_control/unwind_acc_deg_s2") ||
      !positive(j6.unwind_tolerance_deg,
                "j6_control/unwind_tolerance_deg") ||
      !positive(j6.unwind_timeout_sec,
                "j6_control/unwind_timeout_sec") ||
      !positive(j6.feedback_timeout_sec,
                "j6_control/feedback_timeout_sec") ||
      !positive(j6.cartesian_sample_translation_mm,
                "j6_control/cartesian_sample_translation_mm") ||
      !positive(j6.cartesian_sample_rotation_deg,
                "j6_control/cartesian_sample_rotation_deg")) {
    return false;
  }
  if (!execution.dry_run && j6.formal_run_requires_safety &&
      !j6.safety_enabled) {
    return fail("j6_control/safety_enabled",
                "must be true for a formal run");
  }

  const TransferMotionConfig& transfer = config.transfer_motion;
  if (transfer.mode != "cartesian" && transfer.mode != "joint_ik") {
    return fail("transfer_motion/mode",
                "must be cartesian or joint_ik");
  }
  if (!positive(transfer.joint_speed_deg_s,
                "transfer_motion/joint_speed_deg_s") ||
      !positive(transfer.joint_acc_deg_s2,
                "transfer_motion/joint_acc_deg_s2") ||
      !positive(transfer.joint_tolerance_deg,
                "transfer_motion/joint_tolerance_deg") ||
      !positive(transfer.timeout_sec,
                "transfer_motion/timeout_sec") ||
      !positive(transfer.max_joint_jump_deg,
                "transfer_motion/max_joint_jump_deg")) {
    return false;
  }

  const StrategyConfig& strategy = config.strategy;
  if (strategy.required_min_colors_per_row < 1 ||
      strategy.required_min_colors_per_row > 7) {
    return fail("required_strategy/min_colors_per_row", "must be in 1..7");
  }
  if (strategy.advanced_beam_width < 1) {
    return fail("advanced_strategy/beam_width", "must be positive");
  }
  if (!finite(strategy.advanced_max_search_time_sec,
              "advanced_strategy/max_search_time_sec")) {
    return false;
  }

  return true;
}

double PickXOffsetMmForColor(const ExecutionConfig& config, PieceColor color) {
  switch (color) {
    case PieceColor::YELLOW:
      return config.yellow_pick_x_offset_mm;
    case PieceColor::PURPLE:
      return config.purple_pick_x_offset_mm;
    case PieceColor::GREEN:
      return config.green_pick_x_offset_mm;
    case PieceColor::BLUE:
      return config.blue_pick_x_offset_mm;
    case PieceColor::ORANGE:
      return config.orange_pick_x_offset_mm;
    case PieceColor::BROWN:
      return config.brown_pick_x_offset_mm;
    case PieceColor::RED:
      return config.red_pick_x_offset_mm;
    default:
      return 0.0;
  }
}

bool LoadConfig(ros::NodeHandle& private_nh, AppConfig* config, std::string* error) {
  if (config == nullptr) {
    if (error != nullptr) {
      *error = "config pointer is null";
    }
    return false;
  }

  private_nh.param("camera/model", config->camera.model, config->camera.model);
  private_nh.param("camera/ros_namespace", config->camera.ros_namespace,
                   config->camera.ros_namespace);
  private_nh.param("camera/serial_number", config->camera.serial_number,
                   config->camera.serial_number);
  private_nh.param("camera/color_image_topic", config->camera.color_image_topic,
                   config->camera.color_image_topic);
  // Legacy compatibility: older intermediate versions still stored the image topic
  // under vision/image_topic. The new location under camera/ is clearer because it
  // keeps all device-facing information grouped together.
  if (!private_nh.hasParam("camera/color_image_topic")) {
    private_nh.param("vision/image_topic", config->camera.color_image_topic,
                     config->camera.color_image_topic);
  }
  private_nh.param("camera/color_width", config->camera.color_width,
                   config->camera.color_width);
  private_nh.param("camera/color_height", config->camera.color_height,
                   config->camera.color_height);
  private_nh.param("camera/color_fps", config->camera.color_fps,
                   config->camera.color_fps);
  private_nh.param("camera/color_exposure", config->camera.color_exposure,
                   config->camera.color_exposure);
  private_nh.param("camera/color_gain", config->camera.color_gain,
                   config->camera.color_gain);

  private_nh.param("robot/model", config->robot.model, config->robot.model);
  private_nh.param("robot/ip_address", config->robot.ip_address,
                   config->robot.ip_address);
  private_nh.param("robot/ros_namespace", config->robot.ros_namespace,
                   config->robot.ros_namespace);
  private_nh.param("robot/connect_timeout_sec",
                   config->robot.connect_timeout_sec,
                   config->robot.connect_timeout_sec);
  private_nh.param("robot/state_freshness_sec",
                   config->robot.state_freshness_sec,
                   config->robot.state_freshness_sec);

  private_nh.param("vision/mirror_image", config->vision.mirror_image,
                   config->vision.mirror_image);
  private_nh.param("vision/use_kmeans", config->vision.use_kmeans,
                   config->vision.use_kmeans);
  private_nh.param("vision/kmeans_clusters", config->vision.kmeans_clusters,
                   config->vision.kmeans_clusters);
  private_nh.param("vision/kmeans_attempts", config->vision.kmeans_attempts,
                   config->vision.kmeans_attempts);
  private_nh.param("vision/erode_kernel_size", config->vision.erode_kernel_size,
                   config->vision.erode_kernel_size);
  private_nh.param("vision/contour_min_area", config->vision.contour_min_area,
                   config->vision.contour_min_area);
  private_nh.param("vision/contour_max_area", config->vision.contour_max_area,
                   config->vision.contour_max_area);
  private_nh.param("vision/square_ratio_min", config->vision.square_ratio_min,
                   config->vision.square_ratio_min);
  private_nh.param("vision/square_ratio_max", config->vision.square_ratio_max,
                   config->vision.square_ratio_max);
  private_nh.param("vision/coded_ratio_min", config->vision.coded_ratio_min,
                   config->vision.coded_ratio_min);
  private_nh.param("vision/coded_ratio_max", config->vision.coded_ratio_max,
                   config->vision.coded_ratio_max);
  private_nh.param("vision/line_ratio_min", config->vision.line_ratio_min,
                   config->vision.line_ratio_min);
  private_nh.param("vision/line_ratio_max", config->vision.line_ratio_max,
                   config->vision.line_ratio_max);
  private_nh.param("vision/code_sample_margin_px",
                   config->vision.code_sample_margin_px,
                   config->vision.code_sample_margin_px);
  private_nh.param("vision/code_sample_min_on_ratio",
                   config->vision.code_sample_min_on_ratio,
                   config->vision.code_sample_min_on_ratio);
  private_nh.param("vision/code_decode_repair_enabled",
                   config->vision.code_decode_repair_enabled,
                   config->vision.code_decode_repair_enabled);
  private_nh.param("vision/code_decode_max_hamming_distance",
                   config->vision.code_decode_max_hamming_distance,
                   config->vision.code_decode_max_hamming_distance);
  const std::string top_face_prefix = "vision/top_face_refine/";
  TopFaceRefineConfig& top_face = config->vision.top_face_refine;
  private_nh.param(top_face_prefix + "enabled", top_face.enabled,
                   top_face.enabled);
  private_nh.param(top_face_prefix + "required", top_face.required,
                   top_face.required);
  private_nh.param(top_face_prefix + "roi_expand_px", top_face.roi_expand_px,
                   top_face.roi_expand_px);
  private_nh.param(top_face_prefix + "highlight_v_max", top_face.highlight_v_max,
                   top_face.highlight_v_max);
  private_nh.param(top_face_prefix + "hist_h_bins", top_face.hist_h_bins,
                   top_face.hist_h_bins);
  private_nh.param(top_face_prefix + "hist_s_bins", top_face.hist_s_bins,
                   top_face.hist_s_bins);
  private_nh.param(top_face_prefix + "default_h_radius", top_face.default_h_radius,
                   top_face.default_h_radius);
  private_nh.param(top_face_prefix + "default_s_radius", top_face.default_s_radius,
                   top_face.default_s_radius);
  private_nh.param(top_face_prefix + "v_lower_radius", top_face.v_lower_radius,
                   top_face.v_lower_radius);
  private_nh.param(top_face_prefix + "v_upper_radius", top_face.v_upper_radius,
                   top_face.v_upper_radius);
  private_nh.param(top_face_prefix + "red_h_radius", top_face.red_h_radius,
                   top_face.red_h_radius);
  private_nh.param(top_face_prefix + "red_s_radius", top_face.red_s_radius,
                   top_face.red_s_radius);
  private_nh.param(top_face_prefix + "close_kernel", top_face.close_kernel,
                   top_face.close_kernel);
  private_nh.param(top_face_prefix + "open_kernel", top_face.open_kernel,
                   top_face.open_kernel);
  private_nh.param(top_face_prefix + "min_candidate_pixels",
                   top_face.min_candidate_pixels,
                   top_face.min_candidate_pixels);
  private_nh.param(top_face_prefix + "min_peak_pixels", top_face.min_peak_pixels,
                   top_face.min_peak_pixels);
  private_nh.param(top_face_prefix + "min_peak_ratio", top_face.min_peak_ratio,
                   top_face.min_peak_ratio);
  private_nh.param(top_face_prefix + "min_largest_component_ratio",
                   top_face.min_largest_component_ratio,
                   top_face.min_largest_component_ratio);
  private_nh.param(top_face_prefix + "max_second_component_ratio",
                   top_face.max_second_component_ratio,
                   top_face.max_second_component_ratio);
  private_nh.param(top_face_prefix + "max_center_shift_short_side_ratio",
                   top_face.max_center_shift_short_side_ratio,
                   top_face.max_center_shift_short_side_ratio);
  private_nh.param(top_face_prefix + "square_area_ratio_min",
                   top_face.square_area_ratio_min,
                   top_face.square_area_ratio_min);
  private_nh.param(top_face_prefix + "square_area_ratio_max",
                   top_face.square_area_ratio_max,
                   top_face.square_area_ratio_max);
  private_nh.param(top_face_prefix + "coded_area_ratio_min",
                   top_face.coded_area_ratio_min,
                   top_face.coded_area_ratio_min);
  private_nh.param(top_face_prefix + "coded_area_ratio_max",
                   top_face.coded_area_ratio_max,
                   top_face.coded_area_ratio_max);
  private_nh.param(top_face_prefix + "coded_shape_ratio_min",
                   top_face.coded_shape_ratio_min,
                   top_face.coded_shape_ratio_min);
  private_nh.param(top_face_prefix + "coded_shape_ratio_max",
                   top_face.coded_shape_ratio_max,
                   top_face.coded_shape_ratio_max);
  private_nh.param(top_face_prefix + "line_area_ratio_min",
                   top_face.line_area_ratio_min,
                   top_face.line_area_ratio_min);
  private_nh.param(top_face_prefix + "line_area_ratio_max",
                   top_face.line_area_ratio_max,
                   top_face.line_area_ratio_max);

  private_nh.param("vision/expected_total_targets",
                   config->vision.expected_total_targets,
                   config->vision.expected_total_targets);
  private_nh.param("vision/sort_targets_by_position",
                   config->vision.sort_targets_by_position,
                   config->vision.sort_targets_by_position);
  private_nh.param("vision/save_debug_images", config->vision.save_debug_images,
                   config->vision.save_debug_images);
  private_nh.param("vision/debug_output_dir", config->vision.debug_output_dir,
                   config->vision.debug_output_dir);

  private_nh.param("strategy/template_path", config->strategy.template_path,
                   config->strategy.template_path);
  private_nh.param("strategy/expected_commands",
                   config->strategy.expected_commands,
                   config->strategy.expected_commands);
  std::string reference_point_mode = ToCString(config->strategy.reference_point_mode);
  private_nh.param("strategy/reference_point_mode", reference_point_mode,
                   reference_point_mode);
  if (!ParseReferencePointMode(reference_point_mode,
                               &config->strategy.reference_point_mode)) {
    if (error != nullptr) {
      *error = "invalid strategy/reference_point_mode: " +
               reference_point_mode;
    }
    return false;
  }
  private_nh.param("strategy/stable_orange_enabled",
                   config->strategy.stable_orange_enabled,
                   config->strategy.stable_orange_enabled);
  private_nh.param("strategy/stable_red_enabled",
                   config->strategy.stable_red_enabled,
                   config->strategy.stable_red_enabled);
  private_nh.param("strategy/stable_yellow_enabled",
                   config->strategy.stable_yellow_enabled,
                   config->strategy.stable_yellow_enabled);
  private_nh.param("strategy/stable_purple_enabled",
                   config->strategy.stable_purple_enabled,
                   config->strategy.stable_purple_enabled);
  private_nh.param("strategy/stable_green_enabled",
                   config->strategy.stable_green_enabled,
                   config->strategy.stable_green_enabled);
  private_nh.param("strategy/stable_blue_enabled",
                   config->strategy.stable_blue_enabled,
                   config->strategy.stable_blue_enabled);
  private_nh.param("strategy/stable_brown_enabled",
                   config->strategy.stable_brown_enabled,
                   config->strategy.stable_brown_enabled);
  if (!ReadOptionalDoubleArray(private_nh,
                               "strategy/legacy_pick_points/purple_updown_true",
                               &config->strategy.legacy_pick_purple_updown_true,
                               error) ||
      !ReadOptionalDoubleArray(private_nh,
                               "strategy/legacy_pick_points/purple_updown_false",
                               &config->strategy.legacy_pick_purple_updown_false,
                               error) ||
      !ReadOptionalDoubleArray(private_nh,
                               "strategy/legacy_pick_points/yellow_updown_true",
                               &config->strategy.legacy_pick_yellow_updown_true,
                               error) ||
      !ReadOptionalDoubleArray(private_nh,
                               "strategy/legacy_pick_points/yellow_updown_false",
                               &config->strategy.legacy_pick_yellow_updown_false,
                               error) ||
      !ReadOptionalDoubleArray(private_nh, "strategy/legacy_pick_points/blue",
                               &config->strategy.legacy_pick_blue, error) ||
      !ReadOptionalDoubleArray(private_nh, "strategy/legacy_pick_points/green",
                               &config->strategy.legacy_pick_green, error) ||
      !ReadOptionalDoubleArray(private_nh, "strategy/legacy_pick_points/orange",
                               &config->strategy.legacy_pick_orange, error) ||
      !ReadOptionalDoubleArray(private_nh,
                               "strategy/legacy_pick_points/brown_updown_true",
                               &config->strategy.legacy_pick_brown_updown_true,
                               error) ||
      !ReadOptionalDoubleArray(private_nh,
                               "strategy/legacy_pick_points/brown_updown_false",
                               &config->strategy.legacy_pick_brown_updown_false,
                               error) ||
      !ReadOptionalDoubleArray(private_nh, "strategy/legacy_pick_points/red",
                               &config->strategy.legacy_pick_red, error) ||
      !ReadOptionalDoubleArray(private_nh, "strategy/stable_pick_points/orange",
                               &config->strategy.stable_pick_orange, error) ||
      !ReadOptionalDoubleArray(private_nh, "strategy/stable_pick_points/red",
                               &config->strategy.stable_pick_red, error) ||
      !ReadOptionalDoubleArray(private_nh,
                               "strategy/stable_pick_points/yellow_offset",
                               &config->strategy.stable_pick_yellow_offset,
                               error) ||
      !ReadOptionalDoubleArray(private_nh,
                               "strategy/stable_pick_points/purple_offset",
                               &config->strategy.stable_pick_purple_offset,
                               error)) {
    return false;
  }
  private_nh.param("required_strategy/mode",
                   config->strategy.required_mode,
                   config->strategy.required_mode);
  config->strategy.required_mode =
      NormalizeRequiredStrategyMode(config->strategy.required_mode);
  if (config->strategy.required_mode != "support_first" &&
      config->strategy.required_mode != "precomputed_color_diversity") {
    if (error != nullptr) {
      *error = "required_strategy/mode must be support_first or "
               "precomputed_color_diversity";
    }
    return false;
  }
  private_nh.param("required_strategy/precomputed_plan_path",
                   config->strategy.required_precomputed_plan_path,
                   config->strategy.required_precomputed_plan_path);
  private_nh.param("required_strategy/min_colors_per_row",
                   config->strategy.required_min_colors_per_row,
                   config->strategy.required_min_colors_per_row);
  if (config->strategy.required_min_colors_per_row < 1 ||
      config->strategy.required_min_colors_per_row > 7) {
    if (error != nullptr) {
      *error = "required_strategy/min_colors_per_row must be in 1..7";
    }
    return false;
  }
  private_nh.param("required_strategy/verify_precomputed_plan",
                   config->strategy.required_verify_precomputed_plan,
                   config->strategy.required_verify_precomputed_plan);
  private_nh.param("required_strategy/fallback_to_support_first",
                   config->strategy.required_fallback_to_support_first,
                   config->strategy.required_fallback_to_support_first);

  private_nh.param("advanced_strategy/mode",
                   config->strategy.advanced_mode,
                   config->strategy.advanced_mode);
  config->strategy.advanced_mode =
      NormalizeAdvancedStrategyMode(config->strategy.advanced_mode);
  if (config->strategy.advanced_mode != "support_first" &&
      config->strategy.advanced_mode != "row_fullness") {
    if (error != nullptr) {
      *error = "advanced_strategy/mode must be support_first or row_fullness";
    }
    return false;
  }
  private_nh.param("advanced_strategy/beam_width",
                   config->strategy.advanced_beam_width,
                   config->strategy.advanced_beam_width);
  private_nh.param("advanced_strategy/max_expand_per_state",
                   config->strategy.advanced_max_expand_per_state,
                   config->strategy.advanced_max_expand_per_state);
  private_nh.param("advanced_strategy/max_search_nodes",
                   config->strategy.advanced_max_search_nodes,
                   config->strategy.advanced_max_search_nodes);
  private_nh.param("advanced_strategy/max_search_time_sec",
                   config->strategy.advanced_max_search_time_sec,
                   config->strategy.advanced_max_search_time_sec);
  private_nh.param("advanced_strategy/fallback_to_support_first",
                   config->strategy.advanced_fallback_to_support_first,
                   config->strategy.advanced_fallback_to_support_first);

  private_nh.param("yaw_continuity/enabled",
                   config->yaw_continuity.enabled,
                   config->yaw_continuity.enabled);
  private_nh.param("yaw_continuity/pick_yaw_mode",
                   config->yaw_continuity.pick_yaw_mode,
                   config->yaw_continuity.pick_yaw_mode);
  private_nh.param("yaw_continuity/place_yaw_equivalence_enabled",
                   config->yaw_continuity.place_yaw_equivalence_enabled,
                   config->yaw_continuity.place_yaw_equivalence_enabled);
  private_nh.param("yaw_continuity/square_equivalence_deg",
                   config->yaw_continuity.square_equivalence_deg,
                   config->yaw_continuity.square_equivalence_deg);
  private_nh.param("yaw_continuity/line_equivalence_deg",
                   config->yaw_continuity.line_equivalence_deg,
                   config->yaw_continuity.line_equivalence_deg);
  private_nh.param("yaw_continuity/l_equivalence_deg",
                   config->yaw_continuity.l_equivalence_deg,
                   config->yaw_continuity.l_equivalence_deg);
  private_nh.param("yaw_continuity/coded_equivalence_deg",
                   config->yaw_continuity.coded_equivalence_deg,
                   config->yaw_continuity.coded_equivalence_deg);
  private_nh.param("yaw_continuity/green_equivalence_deg",
                   config->yaw_continuity.green_equivalence_deg,
                   config->yaw_continuity.green_equivalence_deg);
  private_nh.param("yaw_continuity/blue_equivalence_deg",
                   config->yaw_continuity.blue_equivalence_deg,
                   config->yaw_continuity.blue_equivalence_deg);
  private_nh.param("yaw_continuity/brown_equivalence_deg",
                   config->yaw_continuity.brown_equivalence_deg,
                   config->yaw_continuity.brown_equivalence_deg);
  private_nh.param("yaw_continuity/interpolation_min_total_distance_mm",
                   config->yaw_continuity.interpolation_min_total_distance_mm,
                   config->yaw_continuity.interpolation_min_total_distance_mm);
  private_nh.param("yaw_continuity/j6_guard_enabled",
                   config->yaw_continuity.j6_guard_enabled,
                   config->yaw_continuity.j6_guard_enabled);
  private_nh.param("yaw_continuity/j6_feedback_required",
                   config->yaw_continuity.j6_feedback_required,
                   config->yaw_continuity.j6_feedback_required);
  private_nh.param("yaw_continuity/j6_feedback_max_age_sec",
                   config->yaw_continuity.j6_feedback_max_age_sec,
                   config->yaw_continuity.j6_feedback_max_age_sec);
  private_nh.param("yaw_continuity/j6_reset_threshold_rad",
                   config->yaw_continuity.j6_reset_threshold_rad,
                   config->yaw_continuity.j6_reset_threshold_rad);
  private_nh.param("yaw_continuity/j6_abort_threshold_rad",
                   config->yaw_continuity.j6_abort_threshold_rad,
                   config->yaw_continuity.j6_abort_threshold_rad);
  private_nh.param("yaw_continuity/j6_neutral_pick_yaw_rad",
                   config->yaw_continuity.j6_neutral_pick_yaw_rad,
                   config->yaw_continuity.j6_neutral_pick_yaw_rad);
  private_nh.param("yaw_continuity/log_each_command",
                   config->yaw_continuity.log_each_command,
                   config->yaw_continuity.log_each_command);

  private_nh.param("j6_control/safety_enabled",
                   config->j6_control.safety_enabled,
                   config->j6_control.safety_enabled);
  private_nh.param("j6_control/auto_unwind_enabled",
                   config->j6_control.auto_unwind_enabled,
                   config->j6_control.auto_unwind_enabled);
  private_nh.param("j6_control/continuity_enabled",
                   config->j6_control.continuity_enabled,
                   config->j6_control.continuity_enabled);
  private_nh.param("j6_control/formal_run_requires_safety",
                   config->j6_control.formal_run_requires_safety,
                   config->j6_control.formal_run_requires_safety);
  private_nh.param("j6_control/center_deg", config->j6_control.center_deg,
                   config->j6_control.center_deg);
  private_nh.param("j6_control/planning_limit_deg",
                   config->j6_control.planning_limit_deg,
                   config->j6_control.planning_limit_deg);
  private_nh.param("j6_control/hard_limit_deg",
                   config->j6_control.hard_limit_deg,
                   config->j6_control.hard_limit_deg);
  private_nh.param("j6_control/prediction_margin_deg",
                   config->j6_control.prediction_margin_deg,
                   config->j6_control.prediction_margin_deg);
  private_nh.param("j6_control/unwind_target_deg",
                   config->j6_control.unwind_target_deg,
                   config->j6_control.unwind_target_deg);
  private_nh.param("j6_control/unwind_speed_deg_s",
                   config->j6_control.unwind_speed_deg_s,
                   config->j6_control.unwind_speed_deg_s);
  private_nh.param("j6_control/unwind_acc_deg_s2",
                   config->j6_control.unwind_acc_deg_s2,
                   config->j6_control.unwind_acc_deg_s2);
  private_nh.param("j6_control/unwind_tolerance_deg",
                   config->j6_control.unwind_tolerance_deg,
                   config->j6_control.unwind_tolerance_deg);
  private_nh.param("j6_control/unwind_timeout_sec",
                   config->j6_control.unwind_timeout_sec,
                   config->j6_control.unwind_timeout_sec);
  private_nh.param("j6_control/feedback_timeout_sec",
                   config->j6_control.feedback_timeout_sec,
                   config->j6_control.feedback_timeout_sec);
  private_nh.param("j6_control/cartesian_sample_translation_mm",
                   config->j6_control.cartesian_sample_translation_mm,
                   config->j6_control.cartesian_sample_translation_mm);
  private_nh.param("j6_control/cartesian_sample_rotation_deg",
                   config->j6_control.cartesian_sample_rotation_deg,
                   config->j6_control.cartesian_sample_rotation_deg);

  private_nh.param("transfer_motion/enabled",
                   config->transfer_motion.enabled,
                   config->transfer_motion.enabled);
  private_nh.param("transfer_motion/mode", config->transfer_motion.mode,
                   config->transfer_motion.mode);
  private_nh.param("transfer_motion/preflight_enabled",
                   config->transfer_motion.preflight_enabled,
                   config->transfer_motion.preflight_enabled);
  private_nh.param("transfer_motion/fallback_before_pick",
                   config->transfer_motion.fallback_before_pick,
                   config->transfer_motion.fallback_before_pick);
  private_nh.param("transfer_motion/joint_speed_deg_s",
                   config->transfer_motion.joint_speed_deg_s,
                   config->transfer_motion.joint_speed_deg_s);
  private_nh.param("transfer_motion/joint_acc_deg_s2",
                   config->transfer_motion.joint_acc_deg_s2,
                   config->transfer_motion.joint_acc_deg_s2);
  private_nh.param("transfer_motion/joint_tolerance_deg",
                   config->transfer_motion.joint_tolerance_deg,
                   config->transfer_motion.joint_tolerance_deg);
  private_nh.param("transfer_motion/timeout_sec",
                   config->transfer_motion.timeout_sec,
                   config->transfer_motion.timeout_sec);
  private_nh.param("transfer_motion/max_joint_jump_deg",
                   config->transfer_motion.max_joint_jump_deg,
                   config->transfer_motion.max_joint_jump_deg);

  private_nh.param("path_optimization/enabled",
                   config->path_optimization.enabled,
                   config->path_optimization.enabled);
  private_nh.param("path_optimization/mode",
                   config->path_optimization.mode,
                   config->path_optimization.mode);
  private_nh.param("path_optimization/translation_weight",
                   config->path_optimization.translation_weight,
                   config->path_optimization.translation_weight);
  private_nh.param("path_optimization/rotation_weight",
                   config->path_optimization.rotation_weight,
                   config->path_optimization.rotation_weight);
  private_nh.param("path_optimization/translation_norm_mm",
                   config->path_optimization.translation_norm_mm,
                   config->path_optimization.translation_norm_mm);
  private_nh.param("path_optimization/rotation_norm_rad",
                   config->path_optimization.rotation_norm_rad,
                   config->path_optimization.rotation_norm_rad);
  private_nh.param("path_optimization/beam_width",
                   config->path_optimization.beam_width,
                   config->path_optimization.beam_width);
  private_nh.param("path_optimization/max_expand_per_state",
                   config->path_optimization.max_expand_per_state,
                   config->path_optimization.max_expand_per_state);
  private_nh.param("path_optimization/log_summary",
                   config->path_optimization.log_summary,
                   config->path_optimization.log_summary);
  private_nh.param("path_optimization/log_each_step",
                   config->path_optimization.log_each_step,
                   config->path_optimization.log_each_step);

  private_nh.param("execution/dry_run", config->execution.dry_run,
                   config->execution.dry_run);
  private_nh.param("execution/use_visual_tray",
                   config->execution.use_visual_tray,
                   config->execution.use_visual_tray);
  if (!ValidateTopFaceRefineConfig(config->vision.top_face_refine, error)) {
    return false;
  }
  if (!std::isfinite(config->camera.color_exposure) ||
      !std::isfinite(config->camera.color_gain) ||
      config->camera.color_exposure < 0.0 || config->camera.color_gain < 0.0) {
    if (error != nullptr) {
      *error = "camera exposure and gain must be finite and non-negative";
    }
    return false;
  }
  if (!config->execution.dry_run &&
      (!config->vision.top_face_refine.enabled ||
       !config->vision.top_face_refine.required)) {
    if (error != nullptr) {
      *error =
          "non-dry-run requires vision/top_face_refine enabled=true and required=true";
    }
    return false;
  }
  private_nh.param("execution/execute_once", config->execution.execute_once,
                   config->execution.execute_once);
  private_nh.param("execution/task_entry_mode",
                   config->execution.task_entry_mode,
                   config->execution.task_entry_mode);
  config->execution.task_entry_mode =
      NormalizeTaskEntryMode(config->execution.task_entry_mode);
  if (config->execution.task_entry_mode != "required" &&
      config->execution.task_entry_mode != "advanced") {
    if (error != nullptr) {
      *error = "execution/task_entry_mode must be required or advanced";
    }
    return false;
  }
  private_nh.param("execution/advanced_expected_total",
                   config->execution.advanced_expected_total,
                   config->execution.advanced_expected_total);
  if (config->execution.advanced_expected_total < 0 ||
      config->execution.advanced_expected_total > 35) {
    if (error != nullptr) {
      *error = "execution/advanced_expected_total must be 0 or 1..35";
    }
    return false;
  }
  if (!ReadOptionalStringVector(private_nh, "execution/advanced_color_order",
                                &config->execution.advanced_color_order,
                                error)) {
    return false;
  }
  private_nh.param("execution/move_service_name",
                   config->execution.move_service_name,
                   config->execution.move_service_name);
  private_nh.param("execution/prepare_xarm_before_go_home",
                   config->execution.prepare_xarm_before_go_home,
                   config->execution.prepare_xarm_before_go_home);
  private_nh.param("execution/go_home_before_vision",
                   config->execution.go_home_before_vision,
                   config->execution.go_home_before_vision);
  private_nh.param("execution/go_home_after_analysis",
                   config->execution.go_home_after_analysis,
                   config->execution.go_home_after_analysis);
  private_nh.param("execution/go_home_after_finish",
                   config->execution.go_home_after_finish,
                   config->execution.go_home_after_finish);
  private_nh.param("execution/wait_for_vision_window_confirm",
                   config->execution.wait_for_vision_window_confirm,
                   config->execution.wait_for_vision_window_confirm);
  private_nh.param("execution/vision_confirm_window_name",
                   config->execution.vision_confirm_window_name,
                   config->execution.vision_confirm_window_name);
  private_nh.param("execution/prepare_arm_before_vision",
                   config->execution.prepare_arm_before_vision,
                   config->execution.prepare_arm_before_vision);
  private_nh.param("execution/prepare_arm_before_execute",
                   config->execution.prepare_arm_before_execute,
                   config->execution.prepare_arm_before_execute);
  private_nh.param("execution/prepare_move_service_name",
                   config->execution.prepare_move_service_name,
                   config->execution.prepare_move_service_name);
  private_nh.param("execution/prepare_mvacc", config->execution.prepare_mvacc,
                   config->execution.prepare_mvacc);
  private_nh.param("execution/prepare_mvvelo", config->execution.prepare_mvvelo,
                   config->execution.prepare_mvvelo);
  private_nh.param("execution/prepare_mvtime", config->execution.prepare_mvtime,
                   config->execution.prepare_mvtime);
  private_nh.param("execution/prepare_mvradii",
                   config->execution.prepare_mvradii,
                   config->execution.prepare_mvradii);
  private_nh.param("execution/timing_report_enabled",
                   config->execution.timing_report_enabled,
                   config->execution.timing_report_enabled);
  private_nh.param("execution/timing_report_output_dir",
                   config->execution.timing_report_output_dir,
                   config->execution.timing_report_output_dir);
  private_nh.param("execution/timing_report_label",
                   config->execution.timing_report_label,
                   config->execution.timing_report_label);
  private_nh.param("execution/pick_x_offset_mm/yellow",
                   config->execution.yellow_pick_x_offset_mm,
                   config->execution.yellow_pick_x_offset_mm);
  private_nh.param("execution/pick_x_offset_mm/purple",
                   config->execution.purple_pick_x_offset_mm,
                   config->execution.purple_pick_x_offset_mm);
  private_nh.param("execution/pick_x_offset_mm/green",
                   config->execution.green_pick_x_offset_mm,
                   config->execution.green_pick_x_offset_mm);
  private_nh.param("execution/pick_x_offset_mm/blue",
                   config->execution.blue_pick_x_offset_mm,
                   config->execution.blue_pick_x_offset_mm);
  private_nh.param("execution/pick_x_offset_mm/orange",
                   config->execution.orange_pick_x_offset_mm,
                   config->execution.orange_pick_x_offset_mm);
  private_nh.param("execution/pick_x_offset_mm/brown",
                   config->execution.brown_pick_x_offset_mm,
                   config->execution.brown_pick_x_offset_mm);
  private_nh.param("execution/pick_x_offset_mm/red",
                   config->execution.red_pick_x_offset_mm,
                   config->execution.red_pick_x_offset_mm);
  if (!ReadOptionalStepPlaceCompensations(
          private_nh,
          "execution/required_step_place_compensation",
          config->strategy.expected_commands,
          &config->required_step_place_compensation,
          error)) {
    return false;
  }

  private_nh.param("move_service/pose_topic", config->move_service.pose_topic,
                   config->move_service.pose_topic);
  private_nh.param("move_service/move_line_service",
                   config->move_service.move_line_service,
                   config->move_service.move_line_service);
  private_nh.param("move_service/move_lineb_service",
                   config->move_service.move_lineb_service,
                   config->move_service.move_lineb_service);
  private_nh.param("move_service/go_home_service",
                   config->move_service.go_home_service,
                   config->move_service.go_home_service);
  private_nh.param("move_service/clear_err_service",
                   config->move_service.clear_err_service,
                   config->move_service.clear_err_service);
  private_nh.param("move_service/motion_ctrl_service",
                   config->move_service.motion_ctrl_service,
                   config->move_service.motion_ctrl_service);
  private_nh.param("move_service/set_mode_service",
                   config->move_service.set_mode_service,
                   config->move_service.set_mode_service);
  private_nh.param("move_service/set_state_service",
                   config->move_service.set_state_service,
                   config->move_service.set_state_service);
  private_nh.param("move_service/move_once_service",
                   config->move_service.move_once_service,
                   config->move_service.move_once_service);
  private_nh.param("move_service/suction_service",
                   config->move_service.suction_service,
                   config->move_service.suction_service);
  private_nh.param("move_service/sleep_topic", config->move_service.sleep_topic,
                   config->move_service.sleep_topic);
  private_nh.param("move_service/wait_for_finish_param",
                   config->move_service.wait_for_finish_param,
                   config->move_service.wait_for_finish_param);
  private_nh.param("move_service/suction_io_num",
                   config->move_service.suction_io_num,
                   config->move_service.suction_io_num);
  private_nh.param("move_service/suction_enabled",
                   config->move_service.suction_enabled,
                   config->move_service.suction_enabled);
  private_nh.param("move_service/wait_position_tolerance_mm",
                   config->move_service.wait_position_tolerance_mm,
                   config->move_service.wait_position_tolerance_mm);
  private_nh.param("move_service/wait_timeout_sec",
                   config->move_service.wait_timeout_sec,
                   config->move_service.wait_timeout_sec);
  private_nh.param("move_service/up_height_mm",
                   config->move_service.up_height_mm,
                   config->move_service.up_height_mm);
  private_nh.param("move_service/approach_height_delta_mm",
                   config->move_service.approach_height_delta_mm,
                   config->move_service.approach_height_delta_mm);
  private_nh.param("move_service/pick_roll_rad",
                   config->move_service.pick_roll_rad,
                   config->move_service.pick_roll_rad);
  private_nh.param("move_service/pick_pitch_rad",
                   config->move_service.pick_pitch_rad,
                   config->move_service.pick_pitch_rad);
  private_nh.param("move_service/pick_yaw_rad",
                   config->move_service.pick_yaw_rad,
                   config->move_service.pick_yaw_rad);
  private_nh.param("move_service/place_roll_rad",
                   config->move_service.place_roll_rad,
                   config->move_service.place_roll_rad);
  private_nh.param("move_service/place_pitch_rad",
                   config->move_service.place_pitch_rad,
                   config->move_service.place_pitch_rad);
  private_nh.param("move_service/place_yaw_pi_guard_enabled",
                   config->move_service.place_yaw_pi_guard_enabled,
                   config->move_service.place_yaw_pi_guard_enabled);
  private_nh.param("move_service/place_yaw_pi_guard_threshold_rad",
                   config->move_service.place_yaw_pi_guard_threshold_rad,
                   config->move_service.place_yaw_pi_guard_threshold_rad);
  private_nh.param("move_service/place_yaw_pi_guard_replacement_rad",
                   config->move_service.place_yaw_pi_guard_replacement_rad,
                   config->move_service.place_yaw_pi_guard_replacement_rad);
  private_nh.param("move_service/motion_profile",
                   config->move_service.motion_profile,
                   config->move_service.motion_profile);
  config->move_service.motion_profile =
      NormalizeMotionProfileName(config->move_service.motion_profile);
  if (config->move_service.motion_profile != "debug" &&
      config->move_service.motion_profile != "continuous") {
    if (error != nullptr) {
      *error = "move_service/motion_profile must be debug/A or continuous/B";
    }
    return false;
  }
  private_nh.param("move_service/motion_queue_sleep_sec",
                   config->move_service.motion_queue_sleep_sec,
                   config->move_service.motion_queue_sleep_sec);
  ReadMotionPathProfile(private_nh, "move_service/debug_profile",
                        &config->move_service.debug_profile);
  ReadMotionPathProfile(private_nh, "move_service/continuous_profile",
                        &config->move_service.continuous_profile);
  private_nh.param("move_service/pick_reach_warn_radius_mm",
                   config->move_service.pick_reach_warn_radius_mm,
                   config->move_service.pick_reach_warn_radius_mm);
  private_nh.param("move_service/pick_reach_hard_limit_radius_mm",
                   config->move_service.pick_reach_hard_limit_radius_mm,
                   config->move_service.pick_reach_hard_limit_radius_mm);
  private_nh.param("move_service/place_release_above_enabled",
                   config->move_service.place_release_above_enabled,
                   config->move_service.place_release_above_enabled);
  private_nh.param("move_service/place_release_above_delta_mm",
                   config->move_service.place_release_above_delta_mm,
                   config->move_service.place_release_above_delta_mm);
  private_nh.param("move_service/place_release_above_dwell_sec",
                   config->move_service.place_release_above_dwell_sec,
                   config->move_service.place_release_above_dwell_sec);
  private_nh.param("move_service/suction_on_delay_sec",
                   config->move_service.suction_on_delay_sec,
                   config->move_service.suction_on_delay_sec);
  private_nh.param("move_service/suction_settle_sec",
                   config->move_service.suction_settle_sec,
                   config->move_service.suction_settle_sec);
  private_nh.param("move_service/suction_off_delay_sec",
                   config->move_service.suction_off_delay_sec,
                   config->move_service.suction_off_delay_sec);
  private_nh.param("move_service/release_settle_sec",
                   config->move_service.release_settle_sec,
                   config->move_service.release_settle_sec);
  private_nh.param("move_service/go_home_on_start",
                   config->move_service.go_home_on_start,
                   config->move_service.go_home_on_start);
  private_nh.param("move_service/go_home_mvvelo",
                   config->move_service.go_home_mvvelo,
                   config->move_service.go_home_mvvelo);
  private_nh.param("move_service/go_home_mvacc",
                   config->move_service.go_home_mvacc,
                   config->move_service.go_home_mvacc);
  private_nh.param("move_service/go_home_mvtime",
                   config->move_service.go_home_mvtime,
                   config->move_service.go_home_mvtime);
  private_nh.param("move_service/move_mvacc",
                   config->move_service.move_mvacc,
                   config->move_service.move_mvacc);
  private_nh.param("move_service/move_mvvelo",
                   config->move_service.move_mvvelo,
                   config->move_service.move_mvvelo);
  private_nh.param("move_service/move_mvtime",
                   config->move_service.move_mvtime,
                   config->move_service.move_mvtime);
  private_nh.param("move_service/move_mvradii",
                   config->move_service.move_mvradii,
                   config->move_service.move_mvradii);

  if (!ReadOptionalFloatVector(private_nh, "execution/standby_pose", 6,
                               &config->execution.standby_pose, error)) {
    return false;
  }
  if (!ReadOptionalPlanarTransform(private_nh,
                                   "calibration/pick_transform",
                                   "execution/pick_transform",
                                   &config->calibration.pick_transform,
                                   error)) {
    return false;
  }
  if (!ReadOptionalPlanarTransform(private_nh,
                                   "calibration/place_transform",
                                   "execution/place_transform",
                                   &config->calibration.place_transform,
                                   error)) {
    return false;
  }
  if (!ReadOptionalHeightModel(private_nh, "move_service/pick_z_model",
                               &config->move_service.pick_z_model, error)) {
    return false;
  }
  if (!ReadOptionalHeightModel(private_nh, "move_service/place_z_model",
                               &config->move_service.place_z_model, error)) {
    return false;
  }

  return ValidateRuntimeConfig(*config, error);
}

std::string DescribeConfig(const AppConfig& config) {
  int nonzero_place_compensation_steps = 0;
  for (const StepPlaceCompensation& item :
       config.required_step_place_compensation) {
    if (std::abs(item.x_mm) > 1e-9 || std::abs(item.y_mm) > 1e-9 ||
        std::abs(item.yaw_deg) > 1e-9) {
      ++nonzero_place_compensation_steps;
    }
  }

  std::ostringstream oss;
  // Keep the summary intentionally operator-centric:
  // one log line should tell us which camera topic, which robot, which transform
  // model, and whether this run is dry-run or real execution.
  oss << "camera=" << config.camera.model
      << ", serial=" << (config.camera.serial_number.empty() ? "<any>" : config.camera.serial_number)
      << ", image_topic=" << config.camera.color_image_topic
      << ", robot_ip=" << config.robot.ip_address
      << ", expected_total_targets=" << config.vision.expected_total_targets
      << ", expected_commands=" << config.strategy.expected_commands
      << ", code_decode_repair="
      << (config.vision.code_decode_repair_enabled ? "true" : "false")
      << ", code_sample_margin=" << config.vision.code_sample_margin_px
      << ", code_max_hamming="
      << config.vision.code_decode_max_hamming_distance
      << ", top_face_refine={enabled:"
      << (config.vision.top_face_refine.enabled ? "true" : "false")
      << ",required:"
      << (config.vision.top_face_refine.required ? "true" : "false")
      << "}"
      << ", reference_point_mode=" << ToCString(config.strategy.reference_point_mode)
      << ", stable_refs={orange:"
      << (config.strategy.stable_orange_enabled ? "true" : "false")
      << ",red:" << (config.strategy.stable_red_enabled ? "true" : "false")
      << ",yellow:" << (config.strategy.stable_yellow_enabled ? "true" : "false")
      << ",purple:" << (config.strategy.stable_purple_enabled ? "true" : "false")
      << ",green:" << (config.strategy.stable_green_enabled ? "true" : "false")
      << ",blue:" << (config.strategy.stable_blue_enabled ? "true" : "false")
      << ",brown:" << (config.strategy.stable_brown_enabled ? "true" : "false")
      << "}"
      << ", required_strategy={mode:" << config.strategy.required_mode
      << ",min_colors:" << config.strategy.required_min_colors_per_row
      << ",verify:"
      << (config.strategy.required_verify_precomputed_plan ? "true" : "false")
      << ",fallback:"
      << (config.strategy.required_fallback_to_support_first ? "true" : "false")
      << "}"
      << ", advanced_strategy={mode:" << config.strategy.advanced_mode
      << ",beam:" << config.strategy.advanced_beam_width
      << ",expand:" << config.strategy.advanced_max_expand_per_state
      << ",nodes:" << config.strategy.advanced_max_search_nodes
      << ",time:" << config.strategy.advanced_max_search_time_sec
      << ",fallback:"
      << (config.strategy.advanced_fallback_to_support_first ? "true" : "false")
      << "}"
      << ", yaw_continuity="
      << (config.yaw_continuity.enabled ? "true" : "false")
      << ", yaw_pick_mode=" << config.yaw_continuity.pick_yaw_mode
      << ", j6_guard="
      << (config.yaw_continuity.j6_guard_enabled ? "true" : "false")
      << ", path_optimization="
      << (config.path_optimization.enabled ? "true" : "false")
      << ", path_mode=" << config.path_optimization.mode
      << ", path_weights={translation:"
      << config.path_optimization.translation_weight
      << ",rotation:" << config.path_optimization.rotation_weight << "}"
      << ", dry_run=" << (config.execution.dry_run ? "true" : "false")
      << ", task_entry_mode=" << config.execution.task_entry_mode
      << ", required_place_compensation="
      << nonzero_place_compensation_steps << "/"
      << config.required_step_place_compensation.size()
      << ", go_home_before_vision="
      << (config.execution.go_home_before_vision ? "true" : "false")
      << ", prepare_xarm_before_go_home="
      << (config.execution.prepare_xarm_before_go_home ? "true" : "false")
      << ", go_home_after_analysis="
      << (config.execution.go_home_after_analysis ? "true" : "false")
      << ", go_home_after_finish="
      << (config.execution.go_home_after_finish ? "true" : "false")
      << ", prepare_arm_before_vision="
      << (config.execution.prepare_arm_before_vision ? "true" : "false")
      << ", placement_source="
      << (config.execution.use_visual_tray
              ? "visual_tray"
              : "static_place_transform")
      << ", pick_transform=" << ToCString(config.calibration.pick_transform.type)
      << ", place_transform=" << ToCString(config.calibration.place_transform.type)
      << ", pick_z_model=" << ToCString(config.move_service.pick_z_model.type)
      << ", place_z_model=" << ToCString(config.move_service.place_z_model.type)
      << ", executor=reference"
      << ", move_mvvelo=" << config.move_service.move_mvvelo
      << ", move_mvacc=" << config.move_service.move_mvacc
      << ", move_mvradii=" << config.move_service.move_mvradii
      << ", template_path=" << config.strategy.template_path;
  return oss.str();
}

const char* ToCString(PlanarTransformType type) {
  switch (type) {
    case PlanarTransformType::kAffine:
      return "affine";
    case PlanarTransformType::kHomography:
      return "homography";
    default:
      return "unknown";
  }
}

const char* ToCString(HeightModelType type) {
  switch (type) {
    case HeightModelType::kPlane:
      return "plane";
    case HeightModelType::kQuadratic:
      return "quadratic";
    default:
      return "unknown";
  }
}

const char* ToCString(ReferencePointMode mode) {
  switch (mode) {
    case ReferencePointMode::kLegacy:
      return "legacy";
    case ReferencePointMode::kStable:
      return "stable";
    default:
      return "unknown";
  }
}

cv::Point2d ApplyPlanarTransform(const PlanarTransform2D& transform, double x, double y) {
  return transform.Apply(x, y);
}

double EvaluateHeightModel(const HeightModel2D& model, double x, double y) {
  return model.Evaluate(x, y);
}

bool IsFinitePoint(const cv::Point2d& point) {
  return std::isfinite(point.x) && std::isfinite(point.y);
}

}  // namespace letbe
