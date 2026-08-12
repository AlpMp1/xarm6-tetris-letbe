#pragma once

#include <functional>
#include <string>

namespace letbe {

struct CameraSettingsRequest {
  bool auto_exposure = false;
  int exposure = 25;
  int gain = 15;
  bool auto_white_balance = true;
  int white_balance = 4600;
};

struct CameraSettingsSnapshot : CameraSettingsRequest {
  bool verified = false;
  double verified_at_sec = 0.0;
};

struct CameraControlCalls {
  std::function<bool(bool, std::string*)> set_auto_exposure;
  std::function<bool(int, std::string*)> set_exposure;
  std::function<bool(int, std::string*)> set_gain;
  std::function<bool(bool, std::string*)> set_auto_white_balance;
  std::function<bool(int, std::string*)> set_white_balance;
  std::function<bool(bool*, std::string*)> get_auto_exposure;
  std::function<bool(int*, std::string*)> get_exposure;
  std::function<bool(int*, std::string*)> get_gain;
  std::function<bool(bool*, std::string*)> get_auto_white_balance;
  std::function<bool(int*, std::string*)> get_white_balance;
  std::function<double()> now_sec;
};

class ColorCameraController {
 public:
  explicit ColorCameraController(CameraControlCalls calls);

  bool Apply(const CameraSettingsRequest& request,
             CameraSettingsSnapshot* actual, std::string* error) const;
  bool Refresh(CameraSettingsSnapshot* actual, std::string* error) const;

 private:
  bool HasAllCallbacks() const;
  CameraControlCalls calls_;
};

}  // namespace letbe

