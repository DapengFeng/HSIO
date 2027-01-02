// Copyright 2026 HSIO contributors
#include "ros/common/bridge.hpp"

#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>

namespace hsio::bridge {
namespace {

Policy checkedPolicy(const Config& config) {
  const auto choice = parsePolicy(config.policy);
  if (!choice) throw std::invalid_argument("unknown policy " + config.policy);
  if (config.parent.empty() || config.child.empty() ||
      config.parent == config.child || config.parent.front() == '/' ||
      config.child.front() == '/')
    throw std::invalid_argument("need distinct, relative frame names");
  if (config.depth < 1 || config.depth > 65536)
    throw std::invalid_argument("queue_depth must be in [1, 65536]");
  return *choice;
}

const char* description(Event event) {
  switch (event) {
    case Event::Invalid:
      return "invalid_measurement";
    case Event::Late:
      return "late";
    case Event::Gap:
      return "gap";
    case Event::Warming:
      return "warming";
    case Event::Ready:
      return "ready";
    case Event::Updated:
      return "updated";
  }
  throw std::logic_error("unknown odometry event");
}

Time stamp(const Imu& message) {
  const auto& t = message.header.stamp;
#if HSIO_ROS == 1
  const auto ns = t.nsec;
#else
  const auto ns = t.nanosec;
  if (t.sec < 0) return -1;
#endif
  if (ns >= kSecond) return -1;
  return static_cast<Time>(t.sec) * kSecond + ns;
}

template <class T>
void xyz(const Vector& v, T* message) {
  message->x = v.x();
  message->y = v.y();
  message->z = v.z();
}

Odom convert(const Imu& message, const State& state, const Config& config) {
  Odom result;
  result.header.stamp = message.header.stamp;
  result.header.frame_id = config.parent;
  result.child_frame_id = config.child;
  const auto& pose = state.pose;
  xyz(pose.position, &result.pose.pose.position);
  auto& q = result.pose.pose.orientation;
  q.x = pose.orientation.x();
  q.y = pose.orientation.y();
  q.z = pose.orientation.z();
  q.w = pose.orientation.w();
  xyz(pose.orientation.conjugate() * state.velocity,
      &result.twist.twist.linear);
  result.twist.twist.angular = message.angular_velocity;
  // Odometry has no unknown-covariance flag. Reserve a large finite diagonal
  // and explicitly mark the absence of a covariance model in diagnostics.
  for (int i = 0; i < 6; ++i) {
    result.pose.covariance[7 * i] = 1e6;
    result.twist.covariance[7 * i] = 1e6;
  }
  return result;
}

template <class T>
void field(Status* s, const std::string& name, const T& value) {
  auto& entry = s->values.emplace_back();
  entry.key = name;
  std::ostringstream stream;
  stream << std::setprecision(17) << value;
  entry.value = stream.str();
}

}  // namespace

Bridge::Bridge(const Config& config)
    : config_(config), policy_(checkedPolicy(config)), estimator_(policy_) {}

void Bridge::reset() {
  // A clock rollback alone cannot distinguish late data from a new epoch.
  offset_ += estimator_.state().segment;
  estimator_ = Odometry(policy_);
  ++resets_;
}

Output Bridge::process(const Imu& message, std::uint64_t loss_reports) {
  Output out;
  ++received_;
  const auto time = stamp(message);
  Event event = Event::Invalid;
  std::string reason;
  if (time < 0) {
    reason = "bad_stamp";
  } else if (message.header.frame_id != config_.child) {
    reason = "frame_mismatch";
  } else if (message.angular_velocity_covariance[0] == -1. ||
             message.linear_acceleration_covariance[0] == -1.) {
    reason = "missing_axis_data";
  } else {
    const auto& w = message.angular_velocity;
    const auto& f = message.linear_acceleration;
    event = estimator_.push({
        time, {w.x, w.y, w.z},
         {f.x, f.y, f.z}
    });
    reason = description(event);
  }
  if (event == Event::Invalid) ++invalid_;
  if (event == Event::Late) ++late_;
  if (event == Event::Gap) ++gaps_;
  const auto& state = estimator_.state();
  if (event == Event::Updated || event == Event::Ready)
    out.odom = convert(message, state, config_);
  if (time >= 0) out.diagnostics.header.stamp = message.header.stamp;
  out.diagnostics.header.frame_id = config_.child;
  auto& info = out.diagnostics.status.emplace_back();
  info.name = "hsio/odometry";
  info.hardware_id = config_.child;
  info.level = event == Event::Invalid                ? Status::ERROR
               : (!out.odom || state.uncertain_start) ? Status::WARN
                                                      : Status::OK;
  info.message = reason;
  info.values.reserve(28);
  field(&info, "policy", config_.policy);
  field(&info, "segment", offset_ + state.segment);
  field(&info, "received", received_);
  field(&info, "invalid", invalid_);
  field(&info, "late", late_);
  field(&info, "gaps", gaps_);
  field(&info, "explicit_resets", resets_);
  field(&info, "published", out.odom.has_value());
  field(&info, "uncertain_start", state.uncertain_start);
  field(&info, "queue_depth", config_.depth);
#if HSIO_ROS == 1
  field(&info, "sequence_gaps", loss_reports);
#else
  field(&info, "middleware_losses", loss_reports);
#endif
  field(&info, "tilt_requested_rad", state.tilt_requested);
  field(&info, "tilt_applied_rad", state.tilt_applied);
  field(&info, "velocity_gain", state.velocity_gain);
  field(&info, "cross_variance", state.cross_variance);
  field(&info, "short_weight", state.short_weight);
  // Values describe the last valid state. One-shot actions only belong
  // to the IMU update that produced them, never to a rejected message.
  const bool updated = event == Event::Updated;
  field(&info, "impulse_active", state.impulse_active);
  field(&info, "impulse_event", updated ? state.impulse_event : "");
  field(&info, "turn_reason", updated ? state.turn.reason : "no_update");
  field(&info, "turn_available", state.turn.available);
  field(&info, "turn_carrying", state.turn.carrying);
  field(&info, "turn_coherence", state.turn.coherence);
  field(&info, "turn_weight", state.turn.weight);
  field(&info, "turn_vx_mps", state.turn.body.x());
  field(&info, "turn_vy_mps", state.turn.body.y());
  field(&info, "turn_vz_mps", state.turn.body.z());
  field(&info, "correction_mps", state.correction.norm());
  field(&info, "covariance", "unestimated");
  return out;
}

}  // namespace hsio::bridge
