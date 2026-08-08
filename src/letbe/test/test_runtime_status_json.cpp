#include <gtest/gtest.h>

#include <string>

#include "letbe/runtime_status_json.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

TEST(RuntimeStatusJsonTest, EmitsOperatorAnglesInDegreesAndStableKeys) {
  letbe::RuntimeStatusSnapshot snapshot;
  snapshot.connection.phase = letbe::RobotConnectionPhase::kReady;
  snapshot.connection.requested_ip = "192.168.1.204";
  snapshot.connection.feedback_fresh = true;
  snapshot.robot.available = true;
  snapshot.robot.joints[5] = 42.5 * kPi / 180.0;
  snapshot.j6_config.center_deg = 0.0;
  snapshot.j6_config.planning_limit_deg = 150.0;
  snapshot.j6_config.hard_limit_deg = 180.0;
  snapshot.execution.step_index = 12;
  snapshot.execution.segment = "joint_transfer";
  snapshot.execution.selected_equivalent_deg = 180.0;
  snapshot.execution.transfer_mode = "joint_ik";
  snapshot.execution.error_code = "none";

  const std::string json = letbe::BuildRuntimeStatusJson(snapshot);

  EXPECT_NE(json.find("\"j6_deg\":42.5"), std::string::npos);
  EXPECT_NE(json.find("\"planning_limit_deg\":150"), std::string::npos);
  EXPECT_NE(json.find("\"hard_limit_deg\":180"), std::string::npos);
  EXPECT_NE(json.find("\"margin_to_planning_deg\":107.5"),
            std::string::npos);
  EXPECT_NE(json.find("\"carrying\":false"), std::string::npos);
  EXPECT_NE(json.find("\"step_index\":12"), std::string::npos);
  EXPECT_NE(json.find("\"segment\":\"joint_transfer\""),
            std::string::npos);
  EXPECT_NE(json.find("\"selected_equivalent_deg\":180"),
            std::string::npos);
  EXPECT_NE(json.find("\"planned_unwind\":false"), std::string::npos);
  EXPECT_NE(json.find("\"last_error_code\":\"none\""),
            std::string::npos);
}

TEST(RuntimeStatusJsonTest, NeverCallsAStartingProcessConnected) {
  letbe::RuntimeStatusSnapshot snapshot;
  snapshot.connection.phase = letbe::RobotConnectionPhase::kStarting;
  snapshot.connection.requested_ip = "192.168.1.204";
  snapshot.connection.process_running = true;

  const std::string json = letbe::BuildRuntimeStatusJson(snapshot);

  EXPECT_NE(json.find("\"connection_state\":\"starting\""),
            std::string::npos);
  EXPECT_NE(json.find("\"connected\":false"), std::string::npos);
}

TEST(RuntimeStatusJsonTest, EscapesStructuredStatusText) {
  letbe::RuntimeStatusSnapshot snapshot;
  snapshot.planning.segment = "pre\"flight";
  snapshot.planning.message = "line1\nline2";

  const std::string json = letbe::BuildRuntimeStatusJson(snapshot);

  EXPECT_NE(json.find("pre\\\"flight"), std::string::npos);
  EXPECT_NE(json.find("line1\\nline2"), std::string::npos);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
