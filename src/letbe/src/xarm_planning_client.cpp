#include "letbe/xarm_planning_client.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <utility>

#include "letbe/arrival_monitor.h"

namespace letbe {
namespace {

constexpr double kPi = 3.14159265358979323846;

template <typename Values>
bool AllFinite(const Values& values) {
  return std::all_of(values.begin(), values.end(),
                     [](double value) { return std::isfinite(value); });
}

MotionResult Failure(MotionErrorCode code, const std::string& message,
                     int controller_ret,
                     const RobotStateSnapshot& state = {}) {
  MotionResult result;
  result.code = code;
  result.message = message;
  result.controller_ret = controller_ret;
  result.final_state = state;
  return result;
}

}  // namespace

XarmPlanningClient::XarmPlanningClient(XarmPlanningCalls calls,
                                       XarmPlanningOptions options)
    : calls_(std::move(calls)), options_(options) {}

IkResult XarmPlanningClient::SolvePose(const Pose6& pose) const {
  IkResult result;
  if (!AllFinite(pose)) {
    result.message = "IK pose must contain six finite values";
    return result;
  }
  if (!calls_.solve_ik) {
    result.message = "IK transport callback is unavailable";
    return result;
  }

  xarm_msgs::SolveIK service;
  service.request.pose.assign(pose.begin(), pose.end());
  if (!calls_.solve_ik(&service)) {
    result.message = "IK service transport failure";
    return result;
  }

  result.controller_ret = service.response.ret;
  result.message = service.response.message;
  if (service.response.ret != 0) {
    return result;
  }
  if (service.response.joints.size() != result.joints.size()) {
    result.message = "IK service must return exactly six joints";
    return result;
  }
  if (!AllFinite(service.response.joints)) {
    result.message = "IK service returned non-finite joints";
    return result;
  }

  std::copy(service.response.joints.begin(), service.response.joints.end(),
            result.joints.begin());
  result.ok = true;
  return result;
}

FkResult XarmPlanningClient::SolveJoints(const Joint6& joints) const {
  FkResult result;
  if (!AllFinite(joints)) {
    result.message = "FK joints must contain six finite values";
    return result;
  }
  if (!calls_.solve_fk) {
    result.message = "FK transport callback is unavailable";
    return result;
  }

  xarm_msgs::SolveFK service;
  service.request.joints.assign(joints.begin(), joints.end());
  if (!calls_.solve_fk(&service)) {
    result.message = "FK service transport failure";
    return result;
  }

  result.controller_ret = service.response.ret;
  result.message = service.response.message;
  if (service.response.ret != 0) {
    return result;
  }
  if (service.response.pose.size() != result.pose.size()) {
    result.message = "FK service must return exactly six pose values";
    return result;
  }
  if (!AllFinite(service.response.pose)) {
    result.message = "FK service returned a non-finite pose";
    return result;
  }

  std::copy(service.response.pose.begin(), service.response.pose.end(),
            result.pose.begin());
  result.ok = true;
  return result;
}

PathCheckResult XarmPlanningClient::CheckJointPath(
    const std::vector<Joint6>& waypoints, double speed_rad_s,
    double acc_rad_s2) const {
  PathCheckResult result;
  if (waypoints.empty()) {
    result.message = "joint path must contain at least one waypoint";
    return result;
  }
  if (!std::isfinite(speed_rad_s) || !std::isfinite(acc_rad_s2) ||
      speed_rad_s < 0.0 || acc_rad_s2 < 0.0) {
    result.message = "joint path speed and acceleration are invalid";
    return result;
  }
  for (const Joint6& waypoint : waypoints) {
    if (!AllFinite(waypoint)) {
      result.message = "joint path contains a non-finite waypoint";
      return result;
    }
  }
  if (!calls_.check_joint_path) {
    result.message = "joint path transport callback is unavailable";
    return result;
  }

  xarm_msgs::CheckJointPath service;
  service.request.dof = 6;
  service.request.mvvelo = static_cast<float>(speed_rad_s);
  service.request.mvacc = static_cast<float>(acc_rad_s2);
  service.request.waypoints.reserve(waypoints.size() * 6);
  for (const Joint6& waypoint : waypoints) {
    service.request.waypoints.insert(service.request.waypoints.end(),
                                     waypoint.begin(), waypoint.end());
  }
  if (!calls_.check_joint_path(&service)) {
    result.message = "joint path service transport failure";
    return result;
  }

  result.controller_ret = service.response.ret;
  result.failing_index = service.response.failing_index;
  result.only_check_result = service.response.only_check_result;
  result.message = service.response.message;
  result.ok = service.response.ret == 0;
  return result;
}

namespace {

bool ValidBlendParameters(const BlendedMotionParameters& parameters) {
  return std::isfinite(parameters.joint_speed_deg_s) &&
         parameters.joint_speed_deg_s > 0.0 &&
         std::isfinite(parameters.joint_acc_deg_s2) &&
         parameters.joint_acc_deg_s2 > 0.0 &&
         std::isfinite(parameters.cartesian_speed_mm_s) &&
         parameters.cartesian_speed_mm_s > 0.0 &&
         std::isfinite(parameters.cartesian_acc_mm_s2) &&
         parameters.cartesian_acc_mm_s2 > 0.0 &&
         std::isfinite(parameters.first_radius_mm) &&
         parameters.first_radius_mm >= 0.0 &&
         std::isfinite(parameters.timeout_sec) &&
         parameters.timeout_sec > 0.0 &&
         std::isfinite(parameters.position_tolerance_mm) &&
         parameters.position_tolerance_mm > 0.0;
}

xarm_msgs::Move CartesianRequest(const Pose6& target,
                                 const BlendedMotionParameters& parameters,
                                 double radius_mm) {
  xarm_msgs::Move service;
  service.request.pose.assign(target.begin(), target.end());
  service.request.mvvelo =
      static_cast<float>(parameters.cartesian_speed_mm_s);
  service.request.mvacc =
      static_cast<float>(parameters.cartesian_acc_mm_s2);
  service.request.mvtime = 0.0F;
  service.request.mvradii = static_cast<float>(radius_mm);
  return service;
}

}  // namespace

BlendedExecutionResult XarmPlanningClient::MoveJointToCartesianBlend(
    const Joint6& joint_target, const Pose6& contact_target,
    const BlendedMotionParameters& parameters) const {
  BlendedExecutionResult execution;
  const RobotStateSnapshot initial_state =
      calls_.read_state ? calls_.read_state() : RobotStateSnapshot{};
  if (!AllFinite(joint_target) || !AllFinite(contact_target) ||
      !ValidBlendParameters(parameters)) {
    execution.motion = Failure(
        MotionErrorCode::kInvalidTarget,
        "blended joint/contact target or parameters are invalid", 0,
        initial_state);
    execution.safe_to_fallback = true;
    return execution;
  }
  if (!std::isfinite(options_.feedback_timeout_sec) ||
      !std::isfinite(options_.poll_interval_sec) ||
      options_.feedback_timeout_sec <= 0.0 ||
      options_.poll_interval_sec <= 0.0 || options_.stable_samples <= 0 ||
      !calls_.move_joint_blended || !calls_.move_line_blended ||
      !calls_.stop_motion || !calls_.read_state || !calls_.now_sec ||
      !calls_.sleep_sec || !calls_.keep_running) {
    execution.motion = Failure(MotionErrorCode::kInvalidTarget,
                               "blended motion adapter is not fully configured",
                               0, initial_state);
    execution.safe_to_fallback = true;
    return execution;
  }

  const double command_started_at = calls_.now_sec();
  if (!std::isfinite(command_started_at)) {
    execution.motion = Failure(MotionErrorCode::kUnsafeState,
                               "blended motion clock is invalid", 0,
                               initial_state);
    execution.safe_to_fallback = true;
    return execution;
  }

  xarm_msgs::Move joint_service;
  joint_service.request.pose.assign(joint_target.begin(), joint_target.end());
  joint_service.request.mvvelo = static_cast<float>(
      parameters.joint_speed_deg_s * kPi / 180.0);
  joint_service.request.mvacc = static_cast<float>(
      parameters.joint_acc_deg_s2 * kPi / 180.0);
  joint_service.request.mvtime = 0.0F;
  joint_service.request.mvradii =
      static_cast<float>(parameters.first_radius_mm);
  if (!calls_.move_joint_blended(&joint_service)) {
    execution.motion = StopAfterSubmittedFailure(Failure(
        MotionErrorCode::kTransport,
        "move_jointb transport failure; submission state unknown", 0,
        calls_.read_state()));
    return execution;
  }
  if (joint_service.response.ret != 0) {
    execution.motion = Failure(MotionErrorCode::kControllerRejected,
                               joint_service.response.message,
                               joint_service.response.ret,
                               calls_.read_state());
    execution.safe_to_fallback = true;
    return execution;
  }

  xarm_msgs::Move contact_service =
      CartesianRequest(contact_target, parameters, 0.0);
  if (!calls_.move_line_blended(&contact_service)) {
    execution.motion = StopAfterSubmittedFailure(Failure(
        MotionErrorCode::kTransport,
        "move_lineb contact transport failure after move_jointb acceptance",
        0, calls_.read_state()));
    return execution;
  }
  if (contact_service.response.ret != 0) {
    execution.motion = StopAfterSubmittedFailure(Failure(
        MotionErrorCode::kControllerRejected, contact_service.response.message,
        contact_service.response.ret, calls_.read_state()));
    return execution;
  }

  execution.motion = WaitForCartesianTarget(contact_target, parameters,
                                             command_started_at);
  if (!execution.motion.ok) {
    execution.motion = StopAfterSubmittedFailure(execution.motion);
  }
  return execution;
}

MotionResult XarmPlanningClient::MoveCartesianToCartesianBlend(
    const Pose6& approach_target, const Pose6& contact_target,
    const BlendedMotionParameters& parameters) const {
  const RobotStateSnapshot initial_state =
      calls_.read_state ? calls_.read_state() : RobotStateSnapshot{};
  if (!AllFinite(approach_target) || !AllFinite(contact_target) ||
      !ValidBlendParameters(parameters) || !calls_.move_line_blended ||
      !calls_.stop_motion || !calls_.read_state || !calls_.now_sec ||
      !calls_.sleep_sec || !calls_.keep_running) {
    return Failure(MotionErrorCode::kInvalidTarget,
                   "Cartesian blend targets or adapter are invalid", 0,
                   initial_state);
  }
  const double command_started_at = calls_.now_sec();
  if (!std::isfinite(command_started_at)) {
    return Failure(MotionErrorCode::kUnsafeState,
                   "Cartesian blend clock is invalid", 0, initial_state);
  }

  xarm_msgs::Move approach_service =
      CartesianRequest(approach_target, parameters, parameters.first_radius_mm);
  if (!calls_.move_line_blended(&approach_service)) {
    return StopAfterSubmittedFailure(Failure(
        MotionErrorCode::kTransport,
        "move_lineb approach transport failure; submission state unknown", 0,
        calls_.read_state()));
  }
  if (approach_service.response.ret != 0) {
    MotionResult rejected = Failure(MotionErrorCode::kControllerRejected,
                                    approach_service.response.message,
                                    approach_service.response.ret,
                                    calls_.read_state());
    return parameters.prior_motion_queued
               ? StopAfterSubmittedFailure(std::move(rejected))
               : rejected;
  }

  xarm_msgs::Move contact_service =
      CartesianRequest(contact_target, parameters, 0.0);
  if (!calls_.move_line_blended(&contact_service)) {
    return StopAfterSubmittedFailure(Failure(
        MotionErrorCode::kTransport,
        "move_lineb contact transport failure after approach acceptance", 0,
        calls_.read_state()));
  }
  if (contact_service.response.ret != 0) {
    return StopAfterSubmittedFailure(Failure(
        MotionErrorCode::kControllerRejected, contact_service.response.message,
        contact_service.response.ret, calls_.read_state()));
  }

  MotionResult result =
      WaitForCartesianTarget(contact_target, parameters, command_started_at);
  return result.ok ? result : StopAfterSubmittedFailure(result);
}

MotionResult XarmPlanningClient::WaitForCartesianTarget(
    const Pose6& target, const BlendedMotionParameters& parameters,
    double command_started_at) const {
  ArrivalTarget arrival_target = ArrivalTarget::Cartesian(target);
  arrival_target.position_tolerance_mm = parameters.position_tolerance_mm;
  arrival_target.require_idle = true;
  ArrivalLimits limits;
  limits.deadline_sec = command_started_at + parameters.timeout_sec;
  limits.feedback_timeout_sec = options_.feedback_timeout_sec;
  limits.feedback_after_sec = command_started_at;
  limits.stable_samples = options_.stable_samples;
  ArrivalMonitor monitor(arrival_target, limits);

  const std::size_t max_observations = static_cast<std::size_t>(
      std::ceil(parameters.timeout_sec / options_.poll_interval_sec)) + 2;
  for (std::size_t observation_index = 0;
       observation_index < max_observations; ++observation_index) {
    if (!calls_.keep_running()) {
      return Failure(MotionErrorCode::kUnsafeState,
                     "ROS stopped while waiting for blended motion", 0,
                     calls_.read_state());
    }
    const RobotStateSnapshot state = calls_.read_state();
    const ArrivalObservation observation =
        monitor.Observe(state, calls_.now_sec());
    if (observation.state != WaitState::kWaiting) {
      return observation.result;
    }
    calls_.sleep_sec(options_.poll_interval_sec);
  }

  return Failure(
      MotionErrorCode::kTimeout,
      "blended motion did not reach final contact before timeout", 0,
      calls_.read_state());
}

MotionResult XarmPlanningClient::StopAfterSubmittedFailure(
    MotionResult failure) const {
  const bool stop_accepted = calls_.stop_motion && calls_.stop_motion();
  failure.message += stop_accepted
                         ? "; controller stop state accepted; suction unchanged"
                         : "; STOP REQUEST FAILED; suction unchanged";
  if (calls_.read_state) {
    failure.final_state = calls_.read_state();
  }
  return failure;
}

}  // namespace letbe
