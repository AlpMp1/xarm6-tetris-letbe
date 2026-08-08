#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "letbe/xarm_prepared_move.h"

namespace {

using letbe::calibration::ExecutePreparedXArmMove;

TEST(XArmPreparedMoveTest, RunsPreparationThenMoveInFixedOrder) {
  std::vector<std::string> calls;
  auto step = [&calls](const std::string& name) {
    return [&calls, name](std::string*) {
      calls.push_back(name);
      return true;
    };
  };

  std::string error;
  EXPECT_TRUE(ExecutePreparedXArmMove(
      step("clear_err"), step("motion_ctrl"), step("set_mode"),
      step("set_state"), step("move_line"), &error));
  EXPECT_EQ(calls, (std::vector<std::string>{
                       "clear_err", "motion_ctrl", "set_mode",
                       "set_state", "move_line"}));
  EXPECT_TRUE(error.empty());
}

TEST(XArmPreparedMoveTest, StopsBeforeMoveWhenPreparationFails) {
  std::vector<std::string> calls;
  auto ok = [&calls](const std::string& name) {
    return [&calls, name](std::string*) {
      calls.push_back(name);
      return true;
    };
  };
  auto fail = [&calls](std::string* error) {
    calls.push_back("motion_ctrl");
    *error = "service returned ret=1";
    return false;
  };

  std::string error;
  EXPECT_FALSE(ExecutePreparedXArmMove(
      ok("clear_err"), fail, ok("set_mode"), ok("set_state"),
      ok("move_line"), &error));
  EXPECT_EQ(calls,
            (std::vector<std::string>{"clear_err", "motion_ctrl"}));
  EXPECT_EQ(error, "motion_ctrl: service returned ret=1");
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
