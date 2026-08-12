#include "letbe/color_camera_control.h"

namespace letbe {
namespace {

void SetErrorIfEmpty(const std::string& fallback, std::string* error) {
  if (error != nullptr && error->empty()) *error = fallback;
}

}  // namespace

ColorCameraController::ColorCameraController(CameraControlCalls calls)
    : calls_(std::move(calls)) {}

bool ColorCameraController::HasAllCallbacks() const {
  return calls_.set_auto_exposure && calls_.set_exposure && calls_.set_gain &&
         calls_.set_auto_white_balance && calls_.set_white_balance &&
         calls_.get_auto_exposure && calls_.get_exposure && calls_.get_gain &&
         calls_.get_auto_white_balance && calls_.get_white_balance &&
         calls_.now_sec;
}

bool ColorCameraController::Apply(const CameraSettingsRequest& request,
                                  CameraSettingsSnapshot* actual,
                                  std::string* error) const {
  if (actual == nullptr || !HasAllCallbacks()) {
    if (actual != nullptr) actual->verified = false;
    if (error != nullptr) *error = "camera_control_callback_missing";
    return false;
  }
  actual->verified = false;
  if (error != nullptr) error->clear();
  if (!calls_.set_auto_exposure(request.auto_exposure, error)) {
    SetErrorIfEmpty("set_auto_exposure_failed", error);
    return false;
  }
  if (!request.auto_exposure) {
    if (!calls_.set_exposure(request.exposure, error)) {
      SetErrorIfEmpty("set_exposure_failed", error);
      return false;
    }
    if (!calls_.set_gain(request.gain, error)) {
      SetErrorIfEmpty("set_gain_failed", error);
      return false;
    }
  }
  if (!calls_.set_auto_white_balance(request.auto_white_balance, error)) {
    SetErrorIfEmpty("set_auto_white_balance_failed", error);
    return false;
  }
  if (!request.auto_white_balance &&
      !calls_.set_white_balance(request.white_balance, error)) {
    SetErrorIfEmpty("set_white_balance_failed", error);
    return false;
  }
  return Refresh(actual, error);
}

bool ColorCameraController::Refresh(CameraSettingsSnapshot* actual,
                                    std::string* error) const {
  if (actual == nullptr || !HasAllCallbacks()) {
    if (actual != nullptr) actual->verified = false;
    if (error != nullptr) *error = "camera_control_callback_missing";
    return false;
  }
  CameraSettingsSnapshot snapshot;
  if (error != nullptr) error->clear();
  if (!calls_.get_auto_exposure(&snapshot.auto_exposure, error) ||
      !calls_.get_exposure(&snapshot.exposure, error) ||
      !calls_.get_gain(&snapshot.gain, error) ||
      !calls_.get_auto_white_balance(&snapshot.auto_white_balance, error) ||
      !calls_.get_white_balance(&snapshot.white_balance, error)) {
    actual->verified = false;
    SetErrorIfEmpty("camera_settings_readback_failed", error);
    return false;
  }
  snapshot.verified = true;
  snapshot.verified_at_sec = calls_.now_sec();
  *actual = snapshot;
  if (error != nullptr) error->clear();
  return true;
}

}  // namespace letbe

