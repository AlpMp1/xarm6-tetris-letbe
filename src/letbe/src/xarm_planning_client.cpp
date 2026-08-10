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

std::vector<Pose6> SampleCartesianPath(
    const Pose6& start, const std::vector<Pose6>& waypoints,
    double max_translation_mm, double max_rotation_rad) {
  std::vector<Pose6> samples;
  if (!AllFinite(start) || !std::isfinite(max_translation_mm) ||
      !std::isfinite(max_rotation_rad) || max_translation_mm <= 0.0 ||
      max_rotation_rad <= 0.0) {
    return samples;
  }

  Pose6 segment_start = start;
  for (const Pose6& target : waypoints) {
    if (!AllFinite(target)) {
      return {};
    }
    const double translation = std::hypot(
        std::hypot(target[0] - segment_start[0],
                   target[1] - segment_start[1]),
        target[2] - segment_start[2]);
    std::array<double, 3> rotation_delta{};
    double maximum_rotation = 0.0;
    for (std::size_t index = 0; index < rotation_delta.size(); ++index) {
      const std::size_t pose_index = index + 3;
      rotation_delta[index] = std::atan2(
          std::sin(target[pose_index] - segment_start[pose_index]),
          std::cos(target[pose_index] - segment_start[pose_index]));
      maximum_rotation =
          std::max(maximum_rotation, std::abs(rotation_delta[index]));
    }
    const std::size_t segment_samples = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::ceil(std::max(
               translation / max_translation_mm,
               maximum_rotation / max_rotation_rad))));
    for (std::size_t step = 1; step <= segment_samples; ++step) {
      const double ratio =
          static_cast<double>(step) / static_cast<double>(segment_samples);
      Pose6 sample{};
      for (std::size_t index = 0; index < 3; ++index) {
        sample[index] = segment_start[index] +
                        (target[index] - segment_start[index]) * ratio;
      }
      for (std::size_t index = 0; index < rotation_delta.size(); ++index) {
        const std::size_t pose_index = index + 3;
        const double angle =
            segment_start[pose_index] + rotation_delta[index] * ratio;
        sample[pose_index] = std::atan2(std::sin(angle), std::cos(angle));
      }
      samples.push_back(sample);
    }
    segment_start = samples.back();
  }
  return samples;
}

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

PathCheckResult XarmPlanningClient::CheckCartesianPath(
    const std::vector<Pose6>& poses, double speed_mm_s,
    double acc_mm_s2, double move_time_sec, double radius_mm) const {
  PathCheckResult result;
  if (poses.empty()) {
    result.message = "cartesian path must contain at least one pose";
    return result;
  }
  if (!std::isfinite(speed_mm_s) || !std::isfinite(acc_mm_s2) ||
      !std::isfinite(move_time_sec) || !std::isfinite(radius_mm) ||
      speed_mm_s < 0.0 || acc_mm_s2 < 0.0 || move_time_sec < 0.0) {
    result.message = "cartesian path motion parameters are invalid";
    return result;
  }
  for (const Pose6& pose : poses) {
    if (!AllFinite(pose)) {
      result.message = "cartesian path contains a non-finite pose";
      return result;
    }
  }
  if (!calls_.check_cartesian_path) {
    result.message = "cartesian path transport callback is unavailable";
    return result;
  }

  xarm_msgs::CheckCartesianPath service;
  service.request.mvvelo = static_cast<float>(speed_mm_s);
  service.request.mvacc = static_cast<float>(acc_mm_s2);
  service.request.mvtime = static_cast<float>(move_time_sec);
  service.request.mvradii = static_cast<float>(radius_mm);
  service.request.poses.reserve(poses.size() * 6);
  for (const Pose6& pose : poses) {
    service.request.poses.insert(service.request.poses.end(),
                                 pose.begin(), pose.end());
  }
  if (!calls_.check_cartesian_path(&service)) {
    result.message = "cartesian path service transport failure";
    return result;
  }

  result.controller_ret = service.response.ret;
  result.failing_index = service.response.failing_index;
  result.only_check_result = service.response.only_check_result;
  result.message = service.response.message;
  result.ok = service.response.ret == 0;
  return result;
}

PathCheckResult XarmPlanningClient::CheckMotionPath(
    const std::vector<ControllerMotionSegment>& segments) const {
  PathCheckResult result;
  if (segments.empty()) {
    result.message = "motion path must contain at least one segment";
    return result;
  }
  if (!calls_.check_motion_path) {
    result.message = "motion path transport callback is unavailable";
    return result;
  }

  xarm_msgs::CheckMotionPath service;
  service.request.segments.reserve(segments.size());
  for (const ControllerMotionSegment& source : segments) {
    if (!AllFinite(source.target) || !std::isfinite(source.speed) ||
        !std::isfinite(source.acceleration) ||
        !std::isfinite(source.move_time) || !std::isfinite(source.radius) ||
        source.speed < 0.0 || source.acceleration < 0.0 ||
        source.move_time < 0.0) {
      result.message = "motion path contains an invalid segment";
      return result;
    }
    xarm_msgs::MotionPathSegment destination;
    destination.motion_type =
        source.primitive == ControllerMotionPrimitive::kCartesian
            ? xarm_msgs::MotionPathSegment::CARTESIAN
            : xarm_msgs::MotionPathSegment::JOINT;
    destination.target.assign(source.target.begin(), source.target.end());
    destination.mvvelo = static_cast<float>(source.speed);
    destination.mvacc = static_cast<float>(source.acceleration);
    destination.mvtime = static_cast<float>(source.move_time);
    destination.mvradii = static_cast<float>(source.radius);
    service.request.segments.push_back(destination);
  }
  if (!calls_.check_motion_path(&service)) {
    result.message = "motion path service transport failure";
    return result;
  }

  result.controller_ret = service.response.ret;
  result.failing_index = service.response.failing_index;
  result.only_check_result = service.response.only_check_result;
  result.message = service.response.message;
  result.ok = service.response.ret == 0;
  return result;
}

MotionResult XarmPlanningClient::MoveJoints(
    const Joint6& target, double speed_deg_s, double acc_deg_s2,
    double timeout_sec) const {
  const RobotStateSnapshot initial_state =
      calls_.read_state ? calls_.read_state() : RobotStateSnapshot{};
  if (!AllFinite(target) || !std::isfinite(speed_deg_s) ||
      !std::isfinite(acc_deg_s2) || !std::isfinite(timeout_sec) ||
      speed_deg_s <= 0.0 || acc_deg_s2 <= 0.0 || timeout_sec <= 0.0) {
    return Failure(MotionErrorCode::kInvalidTarget,
                   "joint target, speed, acceleration or timeout is invalid",
                   0, initial_state);
  }
  if (!std::isfinite(options_.feedback_timeout_sec) ||
      !std::isfinite(options_.j6_center_rad) ||
      !std::isfinite(options_.hard_j6_limit_rad) ||
      !std::isfinite(options_.joint_tolerance_rad) ||
      !std::isfinite(options_.poll_interval_sec) ||
      options_.feedback_timeout_sec <= 0.0 ||
      options_.hard_j6_limit_rad <= 0.0 ||
      options_.joint_tolerance_rad <= 0.0 ||
      options_.poll_interval_sec <= 0.0 || options_.stable_samples <= 0 ||
      !calls_.move_joint || !calls_.read_state || !calls_.now_sec ||
      !calls_.sleep_sec) {
    return Failure(MotionErrorCode::kInvalidTarget,
                   "joint motion adapter is not fully configured", 0,
                   initial_state);
  }

  const double command_started_at = calls_.now_sec();
  if (!std::isfinite(command_started_at)) {
    return Failure(MotionErrorCode::kUnsafeState,
                   "joint motion clock is invalid", 0, initial_state);
  }

  xarm_msgs::Move service;
  service.request.pose.assign(target.begin(), target.end());
  service.request.mvvelo = static_cast<float>(speed_deg_s * kPi / 180.0);
  service.request.mvacc = static_cast<float>(acc_deg_s2 * kPi / 180.0);
  service.request.mvtime = 0.0;
  service.request.mvradii = 0.0;
  if (!calls_.move_joint(&service)) {
    return Failure(MotionErrorCode::kTransport,
                   "move_joint service transport failure", 0,
                   calls_.read_state());
  }
  if (service.response.ret != 0) {
    return Failure(MotionErrorCode::kControllerRejected,
                   service.response.message, service.response.ret,
                   calls_.read_state());
  }

  ArrivalTarget arrival_target = ArrivalTarget::Joint(target);
  arrival_target.joint_tolerance_rad = options_.joint_tolerance_rad;
  ArrivalLimits limits;
  limits.deadline_sec = command_started_at + timeout_sec;
  limits.feedback_timeout_sec = options_.feedback_timeout_sec;
  limits.feedback_after_sec = command_started_at;
  limits.j6_center_rad = options_.j6_center_rad;
  limits.hard_j6_limit_rad = options_.hard_j6_limit_rad;
  limits.stable_samples = options_.stable_samples;
  ArrivalMonitor monitor(arrival_target, limits);

  const std::size_t max_observations = static_cast<std::size_t>(
      std::ceil(timeout_sec / options_.poll_interval_sec)) + 2;
  for (std::size_t observation_index = 0;
       observation_index < max_observations; ++observation_index) {
    const RobotStateSnapshot state = calls_.read_state();
    const ArrivalObservation observation =
        monitor.Observe(state, calls_.now_sec());
    if (observation.state != WaitState::kWaiting) {
      return observation.result;
    }
    calls_.sleep_sec(options_.poll_interval_sec);
  }

  return Failure(MotionErrorCode::kTimeout,
                 "joint motion did not reach its target before timeout", 0,
                 calls_.read_state());
}

}  // namespace letbe
