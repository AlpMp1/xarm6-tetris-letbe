#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "letbe/color_camera_control.h"

namespace letbe {
namespace {

CameraControlCalls RecordingCalls(std::vector<std::string>* calls,
                                  bool* fail_exposure = nullptr) {
  CameraControlCalls fake;
  fake.set_auto_exposure = [calls](bool v, std::string*) {
    calls->push_back("set_auto_exposure:" + std::string(v ? "true" : "false"));
    return true;
  };
  fake.set_exposure = [calls, fail_exposure](int v, std::string* error) {
    calls->push_back("set_exposure:" + std::to_string(v));
    if (fail_exposure != nullptr && *fail_exposure) {
      if (error) *error = "exposure rejected";
      return false;
    }
    return true;
  };
  fake.set_gain = [calls](int v, std::string*) {
    calls->push_back("set_gain:" + std::to_string(v)); return true;
  };
  fake.set_auto_white_balance = [calls](bool v, std::string*) {
    calls->push_back("set_auto_white_balance:" + std::string(v ? "true" : "false"));
    return true;
  };
  fake.set_white_balance = [calls](int v, std::string*) {
    calls->push_back("set_white_balance:" + std::to_string(v)); return true;
  };
  fake.get_auto_exposure = [calls](bool* v, std::string*) {
    calls->push_back("get_auto_exposure"); *v = false; return true;
  };
  fake.get_exposure = [calls](int* v, std::string*) {
    calls->push_back("get_exposure"); *v = 31; return true;
  };
  fake.get_gain = [calls](int* v, std::string*) {
    calls->push_back("get_gain"); *v = 13; return true;
  };
  fake.get_auto_white_balance = [calls](bool* v, std::string*) {
    calls->push_back("get_auto_white_balance"); *v = false; return true;
  };
  fake.get_white_balance = [calls](int* v, std::string*) {
    calls->push_back("get_white_balance"); *v = 4550; return true;
  };
  fake.now_sec = [] { return 9.5; };
  return fake;
}

TEST(ColorCameraControllerTest, DisablesAutomaticModesBeforeManualValues) {
  std::vector<std::string> calls;
  ColorCameraController controller(RecordingCalls(&calls));
  CameraSettingsRequest request;
  request.auto_exposure = false;
  request.exposure = 30;
  request.gain = 12;
  request.auto_white_balance = false;
  request.white_balance = 4500;
  CameraSettingsSnapshot actual;
  ASSERT_TRUE(controller.Apply(request, &actual, nullptr));
  EXPECT_EQ(calls, (std::vector<std::string>{
      "set_auto_exposure:false", "set_exposure:30", "set_gain:12",
      "set_auto_white_balance:false", "set_white_balance:4500",
      "get_auto_exposure", "get_exposure", "get_gain",
      "get_auto_white_balance", "get_white_balance"}));
  EXPECT_TRUE(actual.verified);
  EXPECT_EQ(actual.exposure, 31);
  EXPECT_EQ(actual.gain, 13);
  EXPECT_EQ(actual.white_balance, 4550);
  EXPECT_DOUBLE_EQ(actual.verified_at_sec, 9.5);
}

TEST(ColorCameraControllerTest, AutomaticModesSkipManualWrites) {
  std::vector<std::string> calls;
  ColorCameraController controller(RecordingCalls(&calls));
  CameraSettingsRequest request;
  request.auto_exposure = true;
  request.auto_white_balance = true;
  CameraSettingsSnapshot actual;
  ASSERT_TRUE(controller.Apply(request, &actual, nullptr));
  EXPECT_EQ(calls.front(), "set_auto_exposure:true");
  EXPECT_EQ(calls[1], "set_auto_white_balance:true");
  for (const auto& call : calls) {
    EXPECT_EQ(call.rfind("set_exposure:", 0), std::string::npos);
    EXPECT_EQ(call.rfind("set_gain:", 0), std::string::npos);
    EXPECT_EQ(call.rfind("set_white_balance:", 0), std::string::npos);
  }
}

TEST(ColorCameraControllerTest, SetFailureStopsAndLeavesSnapshotUnverified) {
  std::vector<std::string> calls;
  bool fail = true;
  ColorCameraController controller(RecordingCalls(&calls, &fail));
  CameraSettingsSnapshot actual;
  actual.verified = true;
  std::string error;
  EXPECT_FALSE(controller.Apply(CameraSettingsRequest(), &actual, &error));
  EXPECT_FALSE(actual.verified);
  EXPECT_EQ(error, "exposure rejected");
  EXPECT_EQ(calls.size(), 2U);
}

TEST(ColorCameraControllerTest, RefreshFailsWhenCallbackIsMissing) {
  CameraControlCalls calls;
  ColorCameraController controller(calls);
  CameraSettingsSnapshot snapshot;
  std::string error;
  EXPECT_FALSE(controller.Refresh(&snapshot, &error));
  EXPECT_FALSE(snapshot.verified);
  EXPECT_EQ(error, "camera_control_callback_missing");
}

}  // namespace
}  // namespace letbe

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

