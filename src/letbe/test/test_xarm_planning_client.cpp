#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "letbe/xarm_planning_client.h"

namespace {

constexpr double kPi = 3.14159265358979323846;

letbe::XarmPlanningCalls BaseCalls() {
  letbe::XarmPlanningCalls calls;
  calls.solve_ik = [](xarm_msgs::SolveIK*) { return false; };
  calls.solve_fk = [](xarm_msgs::SolveFK*) { return false; };
  calls.check_cartesian_path = [](xarm_msgs::CheckCartesianPath*) {
    return false;
  };
  calls.check_motion_path = [](xarm_msgs::CheckMotionPath*) { return false; };
  calls.check_joint_path = [](xarm_msgs::CheckJointPath*) { return false; };
  calls.move_joint = [](xarm_msgs::Move*) { return false; };
  calls.read_state = [] { return letbe::RobotStateSnapshot{}; };
  calls.now_sec = [] { return 0.0; };
  calls.sleep_sec = [](double) {};
  return calls;
}

TEST(XarmPlanningClientTest, SolvePoseRejectsTransportFailure) {
  auto calls = BaseCalls();
  letbe::XarmPlanningClient client(calls, letbe::XarmPlanningOptions{});

  const letbe::IkResult result = client.SolvePose(letbe::Pose6{});

  EXPECT_FALSE(result.ok);
  EXPECT_NE(std::string::npos, result.message.find("transport"));
}

TEST(XarmPlanningClientTest, SolvePoseRejectsControllerFailure) {
  auto calls = BaseCalls();
  calls.solve_ik = [](xarm_msgs::SolveIK* service) {
    service->response.ret = 17;
    service->response.message = "no solution";
    return true;
  };
  letbe::XarmPlanningClient client(calls, letbe::XarmPlanningOptions{});

  const letbe::IkResult result = client.SolvePose(letbe::Pose6{});

  EXPECT_FALSE(result.ok);
  EXPECT_EQ(17, result.controller_ret);
  EXPECT_EQ("no solution", result.message);
}

TEST(XarmPlanningClientTest, SolvePoseRejectsWrongJointCount) {
  auto calls = BaseCalls();
  calls.solve_ik = [](xarm_msgs::SolveIK* service) {
    service->response.ret = 0;
    service->response.joints = {0, 1, 2, 3, 4};
    return true;
  };
  letbe::XarmPlanningClient client(calls, letbe::XarmPlanningOptions{});

  const letbe::IkResult result = client.SolvePose(letbe::Pose6{});

  EXPECT_FALSE(result.ok);
  EXPECT_NE(std::string::npos, result.message.find("six"));
}

TEST(XarmPlanningClientTest, SolvePoseRejectsNonFiniteJoints) {
  auto calls = BaseCalls();
  calls.solve_ik = [](xarm_msgs::SolveIK* service) {
    service->response.ret = 0;
    service->response.joints = {
        0, 1, 2, 3, 4, std::numeric_limits<float>::quiet_NaN()};
    return true;
  };
  letbe::XarmPlanningClient client(calls, letbe::XarmPlanningOptions{});

  const letbe::IkResult result = client.SolvePose(letbe::Pose6{});

  EXPECT_FALSE(result.ok);
  EXPECT_NE(std::string::npos, result.message.find("finite"));
}

TEST(XarmPlanningClientTest, SolveJointsRejectsTransportFailure) {
  const letbe::XarmPlanningClient client(BaseCalls(),
                                         letbe::XarmPlanningOptions{});

  const letbe::FkResult result = client.SolveJoints(letbe::Joint6{});

  EXPECT_FALSE(result.ok);
  EXPECT_NE(std::string::npos, result.message.find("transport"));
}

TEST(XarmPlanningClientTest, SolveJointsRejectsControllerFailure) {
  auto calls = BaseCalls();
  calls.solve_fk = [](xarm_msgs::SolveFK* service) {
    service->response.ret = 23;
    service->response.message = "FK unavailable";
    return true;
  };
  const letbe::XarmPlanningClient client(calls,
                                         letbe::XarmPlanningOptions{});

  const letbe::FkResult result = client.SolveJoints(letbe::Joint6{});

  EXPECT_FALSE(result.ok);
  EXPECT_EQ(23, result.controller_ret);
  EXPECT_EQ("FK unavailable", result.message);
}

TEST(XarmPlanningClientTest, SolveJointsRejectsWrongPoseCount) {
  auto calls = BaseCalls();
  calls.solve_fk = [](xarm_msgs::SolveFK* service) {
    service->response.ret = 0;
    service->response.pose = {1, 2, 3, 4, 5};
    return true;
  };
  const letbe::XarmPlanningClient client(calls,
                                         letbe::XarmPlanningOptions{});

  const letbe::FkResult result = client.SolveJoints(letbe::Joint6{});

  EXPECT_FALSE(result.ok);
  EXPECT_NE(std::string::npos, result.message.find("six"));
}

TEST(XarmPlanningClientTest, SolveJointsRejectsNonFinitePose) {
  auto calls = BaseCalls();
  calls.solve_fk = [](xarm_msgs::SolveFK* service) {
    service->response.ret = 0;
    service->response.pose = {
        1, 2, 3, 4, 5, std::numeric_limits<float>::infinity()};
    return true;
  };
  const letbe::XarmPlanningClient client(calls,
                                         letbe::XarmPlanningOptions{});

  const letbe::FkResult result = client.SolveJoints(letbe::Joint6{});

  EXPECT_FALSE(result.ok);
  EXPECT_NE(std::string::npos, result.message.find("finite"));
}

TEST(XarmPlanningClientTest, SolveJointsCopiesRequestAndSuccessfulPose) {
  auto calls = BaseCalls();
  const letbe::Joint6 joints{0.1, -0.2, 0.3, -0.4, 0.5, -0.6};
  const letbe::Pose6 pose{100, 200, 300, 1.0, 0.0, -1.0};
  calls.solve_fk = [joints, pose](xarm_msgs::SolveFK* service) {
    EXPECT_EQ(std::vector<float>(joints.begin(), joints.end()),
              service->request.joints);
    service->response.ret = 0;
    service->response.message = "solved";
    service->response.pose.assign(pose.begin(), pose.end());
    return true;
  };
  const letbe::XarmPlanningClient client(calls,
                                         letbe::XarmPlanningOptions{});

  const letbe::FkResult result = client.SolveJoints(joints);

  EXPECT_TRUE(result.ok) << result.message;
  EXPECT_EQ(pose, result.pose);
  EXPECT_EQ("solved", result.message);
}

TEST(XarmPlanningClientTest, PathFailurePreservesControllerDetails) {
  auto calls = BaseCalls();
  calls.check_joint_path = [](xarm_msgs::CheckJointPath* service) {
    service->response.ret = 19;
    service->response.message = "overspeed";
    service->response.failing_index = 2;
    service->response.only_check_result = 6;
    return true;
  };
  letbe::XarmPlanningClient client(calls, letbe::XarmPlanningOptions{});

  std::vector<letbe::Joint6> waypoints(3);
  const letbe::PathCheckResult result =
      client.CheckJointPath(waypoints, 1.0, 2.0);

  EXPECT_FALSE(result.ok);
  EXPECT_EQ(19, result.controller_ret);
  EXPECT_EQ(2, result.failing_index);
  EXPECT_EQ(6, result.only_check_result);
  EXPECT_EQ("overspeed", result.message);
}

TEST(XarmPlanningClientTest, CartesianPathRoutesPosesAndMotionParameters) {
  auto calls = BaseCalls();
  const std::vector<letbe::Pose6> poses{
      letbe::Pose6{100, 200, 300, 1, 2, 3},
      letbe::Pose6{400, 500, 600, 4, 5, 6}};
  calls.check_cartesian_path = [&poses](xarm_msgs::CheckCartesianPath* service) {
    const std::vector<float> expected{
        100, 200, 300, 1, 2, 3, 400, 500, 600, 4, 5, 6};
    EXPECT_EQ(expected, service->request.poses);
    EXPECT_FLOAT_EQ(380.0F, service->request.mvvelo);
    EXPECT_FLOAT_EQ(1100.0F, service->request.mvacc);
    EXPECT_FLOAT_EQ(0.25F, service->request.mvtime);
    EXPECT_FLOAT_EQ(20.0F, service->request.mvradii);
    service->response.ret = 0;
    service->response.message = "valid";
    service->response.failing_index = -1;
    return true;
  };
  const letbe::XarmPlanningClient client(calls,
                                         letbe::XarmPlanningOptions{});

  const letbe::PathCheckResult result =
      client.CheckCartesianPath(poses, 380.0, 1100.0, 0.25, 20.0);

  EXPECT_TRUE(result.ok) << result.message;
  EXPECT_EQ("valid", result.message);
}

TEST(XarmPlanningClientTest, CartesianPathFailurePreservesOverspeedCode) {
  auto calls = BaseCalls();
  calls.check_cartesian_path = [](xarm_msgs::CheckCartesianPath* service) {
    service->response.ret = 1;
    service->response.failing_index = 0;
    service->response.only_check_result = 24;
    service->response.message = "speed exceeds limit";
    return true;
  };
  const letbe::XarmPlanningClient client(calls,
                                         letbe::XarmPlanningOptions{});

  const letbe::PathCheckResult result = client.CheckCartesianPath(
      {letbe::Pose6{}}, 380.0, 1100.0, 0.0, 20.0);

  EXPECT_FALSE(result.ok);
  EXPECT_EQ(1, result.controller_ret);
  EXPECT_EQ(0, result.failing_index);
  EXPECT_EQ(24, result.only_check_result);
  EXPECT_EQ("speed exceeds limit", result.message);
}

TEST(XarmPlanningClientTest, MixedPathPreservesPrimitiveOrderAndParameters) {
  auto calls = BaseCalls();
  calls.check_motion_path = [](xarm_msgs::CheckMotionPath* service) {
    EXPECT_EQ(3u, service->request.segments.size());
    if (service->request.segments.size() != 3u) {
      return false;
    }
    const auto& pick = service->request.segments[0];
    EXPECT_EQ(xarm_msgs::MotionPathSegment::CARTESIAN, pick.motion_type);
    EXPECT_EQ((std::vector<float>{300, 0, 300, 3, 0, 0}), pick.target);
    EXPECT_FLOAT_EQ(380.0F, pick.mvvelo);
    EXPECT_FLOAT_EQ(1100.0F, pick.mvacc);
    EXPECT_FLOAT_EQ(20.0F, pick.mvradii);
    const auto& transfer = service->request.segments[1];
    EXPECT_EQ(xarm_msgs::MotionPathSegment::JOINT, transfer.motion_type);
    EXPECT_EQ((std::vector<float>{0, 1, 2, 3, 4, 5}), transfer.target);
    EXPECT_NEAR(kPi / 3.0, transfer.mvvelo, 1e-6);
    EXPECT_NEAR(kPi, transfer.mvacc, 1e-6);
    EXPECT_EQ(xarm_msgs::MotionPathSegment::CARTESIAN,
              service->request.segments[2].motion_type);
    service->response.ret = 0;
    service->response.message = "valid";
    return true;
  };
  const letbe::ControllerMotionSegment pick{
      letbe::ControllerMotionPrimitive::kCartesian,
      letbe::Pose6{300, 0, 300, 3, 0, 0}, 380, 1100, 0, 20};
  const letbe::ControllerMotionSegment transfer{
      letbe::ControllerMotionPrimitive::kJoint,
      letbe::Joint6{0, 1, 2, 3, 4, 5}, kPi / 3.0, kPi, 0, 0};
  const letbe::ControllerMotionSegment place{
      letbe::ControllerMotionPrimitive::kCartesian,
      letbe::Pose6{400, 0, 300, 3, 0, 0}, 380, 1100, 0, 20};
  const letbe::XarmPlanningClient client(calls,
                                         letbe::XarmPlanningOptions{});

  const letbe::PathCheckResult result =
      client.CheckMotionPath({pick, transfer, place});

  EXPECT_TRUE(result.ok) << result.message;
}

TEST(XarmPlanningClientTest, MoveJointsConvertsConfiguredDegreesExactlyOnce) {
  auto calls = BaseCalls();
  xarm_msgs::Move captured;
  calls.move_joint = [&captured](xarm_msgs::Move* service) {
    captured.request = service->request;
    service->response.ret = 0;
    service->response.message = "accepted";
    return true;
  };

  letbe::Joint6 target{0.1, -0.2, 0.3, -0.4, 0.5, -0.6};
  letbe::RobotStateSnapshot state;
  state.available = true;
  state.joints = target;
  state.received_at_sec = 10.1;
  state.state = 2;
  calls.read_state = [state] { return state; };
  int now_call = 0;
  calls.now_sec = [&now_call] { return now_call++ == 0 ? 10.0 : 10.2; };

  letbe::XarmPlanningOptions options;
  options.stable_samples = 1;
  letbe::XarmPlanningClient client(calls, options);
  const letbe::MotionResult result =
      client.MoveJoints(target, 60.0, 180.0, 2.0);

  EXPECT_TRUE(result.ok) << result.message;
  ASSERT_EQ(6u, captured.request.pose.size());
  for (std::size_t index = 0; index < target.size(); ++index) {
    EXPECT_NEAR(target[index], captured.request.pose[index], 1e-6);
  }
  EXPECT_NEAR(kPi / 3.0, captured.request.mvvelo, 1e-6);
  EXPECT_NEAR(kPi, captured.request.mvacc, 1e-6);
}

TEST(XarmPlanningClientTest, SamplesCartesianSegmentsWithinBothLimits) {
  const letbe::Pose6 start{0, 0, 0, 0, 0, 0};
  const letbe::Pose6 end{45, 0, 0, 0, 0, 12.0 * kPi / 180.0};

  const std::vector<letbe::Pose6> samples = letbe::SampleCartesianPath(
      start, std::vector<letbe::Pose6>{end}, 20.0, 5.0 * kPi / 180.0);

  ASSERT_EQ(3u, samples.size());
  letbe::Pose6 previous = start;
  for (const letbe::Pose6& sample : samples) {
    EXPECT_LE(std::abs(sample[0] - previous[0]), 20.0 + 1e-9);
    EXPECT_LE(std::abs(sample[5] - previous[5]),
              5.0 * kPi / 180.0 + 1e-9);
    previous = sample;
  }
  EXPECT_NEAR(end[0], samples.back()[0], 1e-9);
  EXPECT_NEAR(end[5], samples.back()[5], 1e-9);
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
