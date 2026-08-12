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
  calls.check_joint_path = [](xarm_msgs::CheckJointPath*) { return false; };
  calls.move_joint_blended = [](xarm_msgs::Move*) { return false; };
  calls.move_line_blended = [](xarm_msgs::Move*) { return false; };
  calls.stop_motion = [] { return true; };
  calls.read_state = [] { return letbe::RobotStateSnapshot{}; };
  calls.now_sec = [] { return 0.0; };
  calls.sleep_sec = [](double) {};
  calls.keep_running = [] { return true; };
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

TEST(XarmPlanningClientTest, JointPathSendsLiveStartAndTargetInOrder) {
  auto calls = BaseCalls();
  const letbe::Joint6 live{0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  const letbe::Joint6 target{0.7, 0.8, 0.9, 1.0, 1.1, 1.2};
  calls.check_joint_path = [&](xarm_msgs::CheckJointPath* service) {
    EXPECT_EQ(service->request.dof, 6);
    EXPECT_EQ(service->request.waypoints,
              (std::vector<float>{0.1F, 0.2F, 0.3F, 0.4F, 0.5F, 0.6F,
                                  0.7F, 0.8F, 0.9F, 1.0F, 1.1F, 1.2F}));
    EXPECT_FLOAT_EQ(service->request.mvvelo, 0.8F);
    EXPECT_FLOAT_EQ(service->request.mvacc, 1.6F);
    service->response.ret = 0;
    service->response.message = "valid";
    return true;
  };
  const letbe::XarmPlanningClient client(calls,
                                         letbe::XarmPlanningOptions{});

  const letbe::PathCheckResult result =
      client.CheckJointPath({live, target}, 0.8, 1.6);

  EXPECT_TRUE(result.ok) << result.message;
}

TEST(XarmPlanningClientTest,
     JointBlendQueuesJointThenExactCartesianContactAndWaitsForContact) {
  auto calls = BaseCalls();
  std::vector<std::string> order;
  xarm_msgs::Move joint_request;
  xarm_msgs::Move contact_request;
  calls.move_joint_blended = [&](xarm_msgs::Move* service) {
    order.push_back("joint");
    joint_request.request = service->request;
    service->response.ret = 0;
    return true;
  };
  calls.move_line_blended = [&](xarm_msgs::Move* service) {
    order.push_back("contact");
    contact_request.request = service->request;
    service->response.ret = 0;
    return true;
  };

  const letbe::Joint6 target{0.1, -0.2, 0.3, -0.4, 0.5, -0.6};
  const letbe::Pose6 contact{401.0, 102.0, 83.0, 3.14, 0.0, -0.6};
  letbe::RobotStateSnapshot state;
  state.available = true;
  state.pose = contact;
  state.received_at_sec = 10.1;
  state.state = 2;
  calls.read_state = [state] { return state; };
  int now_call = 0;
  calls.now_sec = [&now_call] { return now_call++ == 0 ? 10.0 : 10.2; };

  letbe::XarmPlanningOptions options;
  options.stable_samples = 1;
  letbe::XarmPlanningClient client(calls, options);
  letbe::BlendedMotionParameters parameters;
  parameters.joint_speed_deg_s = 80.0;
  parameters.joint_acc_deg_s2 = 180.0;
  parameters.cartesian_speed_mm_s = 380.0;
  parameters.cartesian_acc_mm_s2 = 1100.0;
  parameters.first_radius_mm = 10.0;
  parameters.timeout_sec = 2.0;
  parameters.position_tolerance_mm = 1.0;
  const letbe::BlendedExecutionResult result =
      client.MoveJointToCartesianBlend(target, contact, parameters);

  EXPECT_TRUE(result.motion.ok) << result.motion.message;
  EXPECT_EQ((std::vector<std::string>{"joint", "contact"}), order);
  ASSERT_EQ(6u, joint_request.request.pose.size());
  for (std::size_t index = 0; index < target.size(); ++index) {
    EXPECT_NEAR(target[index], joint_request.request.pose[index], 1e-6);
  }
  EXPECT_NEAR(80.0 * kPi / 180.0, joint_request.request.mvvelo, 1e-6);
  EXPECT_NEAR(kPi, joint_request.request.mvacc, 1e-6);
  EXPECT_FLOAT_EQ(10.0F, joint_request.request.mvradii);
  EXPECT_EQ(std::vector<float>(contact.begin(), contact.end()),
            contact_request.request.pose);
  EXPECT_FLOAT_EQ(380.0F, contact_request.request.mvvelo);
  EXPECT_FLOAT_EQ(1100.0F, contact_request.request.mvacc);
  EXPECT_FLOAT_EQ(0.0F, contact_request.request.mvradii);
  EXPECT_FALSE(result.safe_to_fallback);
}

TEST(XarmPlanningClientTest,
     RejectedFirstJointCommandIsSafeToFallbackWithoutStop) {
  auto calls = BaseCalls();
  int stop_calls = 0;
  calls.stop_motion = [&stop_calls] {
    ++stop_calls;
    return true;
  };
  calls.move_joint_blended = [](xarm_msgs::Move* service) {
    service->response.ret = 17;
    service->response.message = "joint command rejected";
    return true;
  };
  const letbe::XarmPlanningClient client(calls, letbe::XarmPlanningOptions{});
  letbe::BlendedMotionParameters parameters;

  const letbe::BlendedExecutionResult result =
      client.MoveJointToCartesianBlend(letbe::Joint6{}, letbe::Pose6{},
                                       parameters);

  EXPECT_FALSE(result.motion.ok);
  EXPECT_EQ(letbe::MotionErrorCode::kControllerRejected, result.motion.code);
  EXPECT_TRUE(result.safe_to_fallback);
  EXPECT_EQ(stop_calls, 0);
}

TEST(XarmPlanningClientTest,
     UnknownFirstJointSubmissionStopsAndForbidsFallback) {
  auto calls = BaseCalls();
  int stop_calls = 0;
  calls.stop_motion = [&stop_calls] {
    ++stop_calls;
    return true;
  };
  const letbe::XarmPlanningClient client(calls, letbe::XarmPlanningOptions{});
  letbe::BlendedMotionParameters parameters;

  const letbe::BlendedExecutionResult result =
      client.MoveJointToCartesianBlend(letbe::Joint6{}, letbe::Pose6{},
                                       parameters);

  EXPECT_FALSE(result.motion.ok);
  EXPECT_EQ(result.motion.code, letbe::MotionErrorCode::kTransport);
  EXPECT_FALSE(result.safe_to_fallback);
  EXPECT_EQ(stop_calls, 1);
  EXPECT_NE(result.motion.message.find("stop state accepted"),
            std::string::npos);
}

TEST(XarmPlanningClientTest, RejectedContactAfterJointAcceptanceStopsOnce) {
  auto calls = BaseCalls();
  calls.move_joint_blended = [](xarm_msgs::Move* service) {
    service->response.ret = 0;
    return true;
  };
  calls.move_line_blended = [](xarm_msgs::Move* service) {
    service->response.ret = 23;
    service->response.message = "contact rejected";
    return true;
  };
  int stop_calls = 0;
  calls.stop_motion = [&stop_calls] {
    ++stop_calls;
    return true;
  };
  const letbe::XarmPlanningClient client(calls, letbe::XarmPlanningOptions{});
  letbe::BlendedMotionParameters parameters;

  const letbe::BlendedExecutionResult result =
      client.MoveJointToCartesianBlend(letbe::Joint6{}, letbe::Pose6{},
                                       parameters);

  EXPECT_FALSE(result.motion.ok);
  EXPECT_EQ(23, result.motion.controller_ret);
  EXPECT_FALSE(result.safe_to_fallback);
  EXPECT_EQ(stop_calls, 1);
}

TEST(XarmPlanningClientTest, FinalContactTimeoutStopsOnce) {
  auto calls = BaseCalls();
  calls.move_joint_blended = [](xarm_msgs::Move* service) {
    service->response.ret = 0;
    return true;
  };
  calls.move_line_blended = [](xarm_msgs::Move* service) {
    service->response.ret = 0;
    return true;
  };
  int stop_calls = 0;
  calls.stop_motion = [&stop_calls] {
    ++stop_calls;
    return true;
  };
  letbe::RobotStateSnapshot moving;
  moving.available = true;
  moving.state = 1;
  moving.received_at_sec = 1.1;
  calls.read_state = [moving] { return moving; };
  double now = 1.0;
  calls.now_sec = [&now] {
    now += 0.2;
    return now;
  };
  letbe::XarmPlanningOptions options;
  options.poll_interval_sec = 0.1;
  options.stable_samples = 1;
  const letbe::XarmPlanningClient client(calls, options);
  letbe::BlendedMotionParameters parameters;
  parameters.timeout_sec = 0.3;

  const letbe::BlendedExecutionResult result =
      client.MoveJointToCartesianBlend(letbe::Joint6{}, letbe::Pose6{},
                                       parameters);

  EXPECT_FALSE(result.motion.ok);
  EXPECT_EQ(letbe::MotionErrorCode::kTimeout, result.motion.code);
  EXPECT_EQ(stop_calls, 1);
}

TEST(XarmPlanningClientTest,
     CartesianFallbackQueuesApproachThenZeroRadiusContact) {
  auto calls = BaseCalls();
  std::vector<float> radii;
  calls.move_line_blended = [&radii](xarm_msgs::Move* service) {
    radii.push_back(service->request.mvradii);
    service->response.ret = 0;
    return true;
  };
  const letbe::Pose6 contact{400.0, 100.0, 80.0, 3.14, 0.0, 0.0};
  letbe::RobotStateSnapshot state;
  state.available = true;
  state.state = 2;
  state.pose = contact;
  state.received_at_sec = 1.1;
  calls.read_state = [state] { return state; };
  int now_calls = 0;
  calls.now_sec = [&now_calls] { return now_calls++ == 0 ? 1.0 : 1.2; };
  letbe::XarmPlanningOptions options;
  options.stable_samples = 1;
  const letbe::XarmPlanningClient client(calls, options);
  letbe::BlendedMotionParameters parameters;
  parameters.first_radius_mm = 25.0;

  const letbe::MotionResult result = client.MoveCartesianToCartesianBlend(
      letbe::Pose6{}, contact, parameters);

  EXPECT_TRUE(result.ok) << result.message;
  EXPECT_EQ((std::vector<float>{25.0F, 0.0F}), radii);
}

TEST(XarmPlanningClientTest,
     RejectedCartesianApproachStopsWhenPriorMotionIsQueued) {
  auto calls = BaseCalls();
  calls.move_line_blended = [](xarm_msgs::Move* service) {
    service->response.ret = 31;
    service->response.message = "approach rejected";
    return true;
  };
  int stop_calls = 0;
  calls.stop_motion = [&stop_calls] {
    ++stop_calls;
    return true;
  };
  const letbe::XarmPlanningClient client(calls,
                                         letbe::XarmPlanningOptions{});
  letbe::BlendedMotionParameters parameters;
  parameters.prior_motion_queued = true;

  const letbe::MotionResult result = client.MoveCartesianToCartesianBlend(
      letbe::Pose6{}, letbe::Pose6{}, parameters);

  EXPECT_FALSE(result.ok);
  EXPECT_EQ(31, result.controller_ret);
  EXPECT_EQ(1, stop_calls);
  EXPECT_NE(result.message.find("stop state accepted"), std::string::npos);
}

TEST(XarmPlanningClientTest, FinalContactMustBeIdleBeforeBlendCompletes) {
  auto calls = BaseCalls();
  calls.move_joint_blended = [](xarm_msgs::Move* service) {
    service->response.ret = 0;
    return true;
  };
  calls.move_line_blended = [](xarm_msgs::Move* service) {
    service->response.ret = 0;
    return true;
  };
  const letbe::Pose6 contact{400.0, 100.0, 80.0, 3.14, 0.0, 0.0};
  letbe::RobotStateSnapshot state;
  state.available = true;
  state.pose = contact;
  state.state = 1;
  state.received_at_sec = 1.1;
  int reads = 0;
  calls.read_state = [&] {
    ++reads;
    if (reads >= 3) {
      state.state = 2;
      state.received_at_sec = 1.2;
    }
    return state;
  };
  double now = 1.0;
  calls.now_sec = [&] {
    const double value = now;
    now += 0.1;
    return value;
  };
  letbe::XarmPlanningOptions options;
  options.stable_samples = 1;
  const letbe::XarmPlanningClient client(calls, options);

  const letbe::BlendedExecutionResult result =
      client.MoveJointToCartesianBlend(letbe::Joint6{}, contact,
                                       letbe::BlendedMotionParameters{});

  EXPECT_TRUE(result.motion.ok) << result.motion.message;
  EXPECT_GE(reads, 3);
  EXPECT_EQ(2, result.motion.final_state.state);
}

TEST(XarmPlanningClientTest, StopFailureIsVisibleAfterPartialBlend) {
  auto calls = BaseCalls();
  calls.move_joint_blended = [](xarm_msgs::Move* service) {
    service->response.ret = 0;
    return true;
  };
  calls.stop_motion = [] { return false; };
  const letbe::XarmPlanningClient client(calls, letbe::XarmPlanningOptions{});
  letbe::BlendedMotionParameters parameters;

  const letbe::BlendedExecutionResult result =
      client.MoveJointToCartesianBlend(letbe::Joint6{}, letbe::Pose6{},
                                       parameters);

  EXPECT_FALSE(result.motion.ok);
  EXPECT_NE(result.motion.message.find("STOP REQUEST FAILED"),
            std::string::npos);
}

TEST(XarmPlanningClientTest, RosShutdownDuringFinalWaitStopsImmediately) {
  auto calls = BaseCalls();
  calls.move_joint_blended = [](xarm_msgs::Move* service) {
    service->response.ret = 0;
    return true;
  };
  calls.move_line_blended = [](xarm_msgs::Move* service) {
    service->response.ret = 0;
    return true;
  };
  int stop_calls = 0;
  calls.stop_motion = [&stop_calls] {
    ++stop_calls;
    return true;
  };
  calls.keep_running = [] { return false; };
  letbe::RobotStateSnapshot state;
  state.available = true;
  state.state = 1;
  state.received_at_sec = 1.1;
  calls.read_state = [state] { return state; };
  calls.now_sec = [] { return 1.0; };
  int sleep_calls = 0;
  calls.sleep_sec = [&sleep_calls](double) { ++sleep_calls; };
  const letbe::XarmPlanningClient client(calls,
                                         letbe::XarmPlanningOptions{});

  const letbe::BlendedExecutionResult result =
      client.MoveJointToCartesianBlend(letbe::Joint6{}, letbe::Pose6{},
                                       letbe::BlendedMotionParameters{});

  EXPECT_FALSE(result.motion.ok);
  EXPECT_EQ(letbe::MotionErrorCode::kUnsafeState, result.motion.code);
  EXPECT_EQ(1, stop_calls);
  EXPECT_EQ(0, sleep_calls);
  EXPECT_NE(std::string::npos, result.motion.message.find("ROS stopped"));
}

}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
