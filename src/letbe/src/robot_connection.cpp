#include "letbe/robot_connection.h"

#include <algorithm>
#include <cctype>
#include <sstream>
#include <vector>

namespace letbe {

const char* ToCString(RobotConnectionPhase phase) {
  switch (phase) {
    case RobotConnectionPhase::kStopped:
      return "stopped";
    case RobotConnectionPhase::kStarting:
      return "starting";
    case RobotConnectionPhase::kReady:
      return "ready";
    case RobotConnectionPhase::kFailed:
      return "failed";
  }
  return "failed";
}

bool ValidateIpv4Literal(const std::string& input,
                         std::string* normalized,
                         std::string* error) {
  const auto fail = [&](const std::string& reason) {
    if (normalized != nullptr) {
      normalized->clear();
    }
    if (error != nullptr) {
      *error = reason;
    }
    return false;
  };

  if (input.find('\n') != std::string::npos ||
      input.find('\r') != std::string::npos) {
    return fail("robot IP must not contain line breaks");
  }
  std::size_t first = 0;
  while (first < input.size() && input[first] == ' ') {
    ++first;
  }
  std::size_t last = input.size();
  while (last > first && input[last - 1] == ' ') {
    --last;
  }
  const std::string value = input.substr(first, last - first);
  if (value.empty()) {
    return fail("robot IP is empty");
  }

  std::vector<int> octets;
  std::size_t begin = 0;
  while (begin <= value.size()) {
    const std::size_t dot = value.find('.', begin);
    const std::size_t end =
        dot == std::string::npos ? value.size() : dot;
    if (end == begin) {
      return fail("robot IP must contain four decimal octets");
    }
    int octet = 0;
    for (std::size_t i = begin; i < end; ++i) {
      const unsigned char c = static_cast<unsigned char>(value[i]);
      if (!std::isdigit(c)) {
        return fail("robot IP must contain decimal digits and dots only");
      }
      octet = octet * 10 + (value[i] - '0');
      if (octet > 255) {
        return fail("robot IP octets must be in 0..255");
      }
    }
    octets.push_back(octet);
    if (dot == std::string::npos) {
      break;
    }
    begin = dot + 1;
  }
  if (octets.size() != 4) {
    return fail("robot IP must contain exactly four decimal octets");
  }

  std::ostringstream out;
  out << octets[0] << '.' << octets[1] << '.' << octets[2] << '.'
      << octets[3];
  if (normalized != nullptr) {
    *normalized = out.str();
  }
  if (error != nullptr) {
    error->clear();
  }
  return true;
}

void RobotConnectionTracker::Start(const std::string& ip, double now_sec,
                                   std::uint64_t feedback_generation) {
  if (requested_ip_ != ip) {
    calibration_confirmed_ip_.clear();
  }
  started_ = true;
  requested_ip_ = ip;
  start_time_sec_ = now_sec;
  start_feedback_generation_ = feedback_generation;
  latest_feedback_generation_ = feedback_generation;
  latest_feedback_time_sec_ = now_sec;
}

void RobotConnectionTracker::Stop() {
  started_ = false;
  requested_ip_.clear();
  calibration_confirmed_ip_.clear();
  start_time_sec_ = 0.0;
  start_feedback_generation_ = 0;
  latest_feedback_generation_ = 0;
  latest_feedback_time_sec_ = 0.0;
}

void RobotConnectionTracker::OnFeedback(std::uint64_t generation,
                                        double now_sec) {
  if (generation < latest_feedback_generation_) {
    return;
  }
  latest_feedback_generation_ = generation;
  latest_feedback_time_sec_ = now_sec;
}

bool RobotConnectionTracker::ConfirmCalibration(
    const RobotConnectionSnapshot& current, std::string* error) {
  if (current.phase != RobotConnectionPhase::kReady ||
      current.requested_ip.empty()) {
    if (error != nullptr) {
      *error = "calibration can be confirmed only for a ready robot";
    }
    return false;
  }
  calibration_confirmed_ip_ = current.requested_ip;
  if (error != nullptr) {
    error->clear();
  }
  return true;
}

RobotConnectionSnapshot RobotConnectionTracker::Snapshot(
    double now_sec, bool process_running, double connect_timeout_sec,
    double freshness_sec) const {
  RobotConnectionSnapshot snapshot;
  snapshot.requested_ip = requested_ip_;
  snapshot.process_running = process_running;
  snapshot.feedback_generation = latest_feedback_generation_;

  if (!started_) {
    snapshot.phase = RobotConnectionPhase::kStopped;
    snapshot.reason = "driver is stopped";
    return snapshot;
  }
  if (!process_running) {
    snapshot.phase = RobotConnectionPhase::kFailed;
    snapshot.reason = "driver process exited";
    return snapshot;
  }

  const bool has_new_feedback =
      latest_feedback_generation_ > start_feedback_generation_;
  snapshot.feedback_age_sec =
      has_new_feedback ? std::max(0.0, now_sec - latest_feedback_time_sec_)
                       : std::max(0.0, now_sec - start_time_sec_);
  snapshot.feedback_fresh =
      has_new_feedback && snapshot.feedback_age_sec <= freshness_sec;
  if (snapshot.feedback_fresh) {
    snapshot.phase = RobotConnectionPhase::kReady;
    snapshot.calibration_confirmed =
        calibration_confirmed_ip_ == requested_ip_;
    return snapshot;
  }
  if (has_new_feedback) {
    snapshot.phase = RobotConnectionPhase::kFailed;
    snapshot.reason = "robot feedback is stale";
    return snapshot;
  }
  if (now_sec - start_time_sec_ >= connect_timeout_sec) {
    snapshot.phase = RobotConnectionPhase::kFailed;
    snapshot.reason = "timed out waiting for robot feedback";
    return snapshot;
  }
  snapshot.phase = RobotConnectionPhase::kStarting;
  snapshot.reason = "waiting for new robot feedback";
  return snapshot;
}

}  // namespace letbe
