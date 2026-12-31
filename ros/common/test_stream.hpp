// Copyright 2026 HSIO contributors
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "ros/common/bridge.hpp"

namespace hsio::bridge::test {

inline void check(bool ok, const std::string& reason) {
  if (!ok) throw std::runtime_error(reason);
}

inline std::string value(const Status& status, const std::string& key) {
  const auto it = std::find_if(status.values.begin(), status.values.end(),
                               [&](const auto& kv) { return kv.key == key; });
  if (it == status.values.end())
    throw std::runtime_error("missing diagnostic " + key);
  return it->value;
}

template <typename Stamp>
Time timeOf(const Stamp& t) {
#if HSIO_ROS == 1
  return static_cast<Time>(t.sec) * kSecond + t.nsec;
#else
  return static_cast<Time>(t.sec) * kSecond + t.nanosec;
#endif
}

inline Imu encode(const Sample& x) {
  Imu message;
  message.header.frame_id = "imu_link";
  auto& t = message.header.stamp;
  t.sec = x.time / kSecond;
#if HSIO_ROS == 1
  t.nsec = x.time % kSecond;
#else
  t.nanosec = x.time % kSecond;
#endif
  message.linear_acceleration.x = x.force.x();
  message.linear_acceleration.y = x.force.y();
  message.linear_acceleration.z = x.force.z();
  message.angular_velocity.x = x.gyro.x();
  message.angular_velocity.y = x.gyro.y();
  message.angular_velocity.z = x.gyro.z();
  // Deliberately unusable. The adapter must never consume orientation.
  message.orientation.w = std::numeric_limits<double>::quiet_NaN();
  return message;
}

struct Frame {
  Sample x;
  Imu message;
  std::string rejection;
  bool reset = false;
};

inline std::vector<Frame> frames() {
  std::vector<Frame> frames;
  for (int segment = 0; segment < 2; ++segment) {
    const Time origin = (segment == 0 ? 1700000000LL : 3LL) * kSecond + 13;
    for (int i = 0; i <= (segment == 0 ? 180 : 82); ++i) {
      // A known 420-ms hole tests missing samples independent of middleware.
      if (segment == 0 && i >= 90 && i < 110) continue;
      Sample x{origin + i * (kSecond / 50), Vector::Zero(),
               kGravity * Vector::UnitZ()};
      if (i > 50 && i < 90) {
        x.gyro = Vector(0.2, -0.11, 1.15);
        x.force = Vector(1.8, -0.2, kGravity + 0.12);
      }
      frames.push_back({x, encode(x), "", segment == 1 && i == 0});
      if (segment != 0 || i != 61) continue;
      // Delayed frames must not contaminate the next usable sample.
      x.force.x() = 99.;
      frames.push_back({x, encode(x), ""});
      --x.time;
      frames.push_back({x, encode(x), ""});
      x.time += 100;
      Imu message = encode(x);
      message.header.frame_id = "wrong_sensor";
      frames.push_back({x, message, "frame_mismatch"});
      message = encode(x);
      message.angular_velocity_covariance[0] = -1.;
      frames.push_back({x, message, "missing_axis_data"});
      x.force.z() = std::numeric_limits<double>::infinity();
      frames.push_back({x, encode(x), ""});
    }
  }
  return frames;
}

template <class XYZ>
Vector point(const XYZ& p) {
  return {p.x, p.y, p.z};
}

// The expected state is driven by the source samples, independently of the
// ROS conversion code and of the node's handling of queues and time.
class Reference {
 public:
  explicit Reference(Policy policy) : policy_(policy), core_(policy) {}

  bool advance(const Frame& f) {
    if (f.reset) {
      offset_ += core_.state().segment;
      core_ = Odometry(policy_);
      ++resets_;
    }
    ++received_;
    if (!f.rejection.empty()) {
      reason_ = f.rejection;
      ++invalid_;
      return false;
    }
    switch (core_.push(f.x)) {
      case Event::Invalid:
        reason_ = "invalid_measurement";
        ++invalid_;
        break;
      case Event::Late:
        reason_ = "late";
        ++late_;
        break;
      case Event::Gap:
        reason_ = "gap";
        ++gaps_;
        break;
      case Event::Warming:
        reason_ = "warming";
        break;
      case Event::Ready:
        reason_ = "ready";
        return true;
      case Event::Updated:
        reason_ = "updated";
        return true;
    }
    return false;
  }

  void verify(const Frame& f, const Output& output, bool expected) const {
    constexpr double tol = 1e-8;
    const auto& state = core_.state();
    const auto& d = output.diagnostics;
    check(d.status.size() == 1 && timeOf(d.header.stamp) == f.x.time,
          "diagnostic count or time");
    const auto& status = d.status.front();
    check(status.message == reason_, "wrong event " + status.message);
    check(parsePolicy(value(status, "policy")) == policy_, "wrong policy");
    check(value(status, "segment") == std::to_string(offset_ + state.segment),
          "wrong segment");
    check(value(status, "received") == std::to_string(received_) &&
              value(status, "gaps") == std::to_string(gaps_) &&
              value(status, "invalid") == std::to_string(invalid_) &&
              value(status, "late") == std::to_string(late_) &&
              value(status, "explicit_resets") == std::to_string(resets_),
          "wrong input counter");
    check(
        value(status, "uncertain_start") == (state.uncertain_start ? "1" : "0"),
        "wrong quality");
    check(value(status, "covariance") == "unestimated", "silent covariance");
    check(std::abs(std::stod(value(status, "tilt_applied_rad")) -
                   state.tilt_applied) < tol &&
              std::abs(std::stod(value(status, "velocity_gain")) -
                       state.velocity_gain) < tol &&
              std::abs(std::stod(value(status, "cross_variance")) -
                       state.cross_variance) < tol &&
              std::abs(std::stod(value(status, "short_weight")) -
                       state.short_weight) < tol,
          "rule diagnostics");
    const bool updated = reason_ == "updated";
    check(value(status, "impulse_event") ==
                  (updated ? state.impulse_event : "") &&
              value(status, "turn_reason") ==
                  (updated ? state.turn.reason : "no_update") &&
              value(status, "impulse_active") ==
                  (state.impulse_active ? "1" : "0") &&
              value(status, "turn_carrying") ==
                  (state.turn.carrying ? "1" : "0") &&
              value(status, "turn_available") ==
                  (state.turn.available ? "1" : "0"),
          "motion decision diagnostics");
    auto near = [&](const char* name, double x) {
      return std::abs(std::stod(value(status, name)) - x) < tol;
    };
    check(near("turn_coherence", state.turn.coherence) &&
              near("turn_weight", state.turn.weight) &&
              near("turn_vx_mps", state.turn.body.x()) &&
              near("turn_vy_mps", state.turn.body.y()) &&
              near("turn_vz_mps", state.turn.body.z()),
          "turn velocity diagnostics");
    check(output.odom.has_value() == expected &&
              value(status, "published") == (expected ? "1" : "0"),
          "wrong publication decision");
    if (!expected) return;
    const auto& odom = *output.odom;
    check(odom.header.frame_id == "odom" && odom.child_frame_id == "imu_link",
          "wrong frame");
    check(timeOf(odom.header.stamp) == f.x.time, "wrong sample time");
    const auto& p = odom.pose.pose;
    const auto& q = p.orientation;
    check((point(p.position) - state.pose.position).norm() < tol &&
              state.pose.orientation.angularDistance(
                  Rotation(q.w, q.x, q.y, q.z)) < tol,
          "wrong pose");
    check((point(odom.twist.twist.linear) -
           state.pose.orientation.conjugate() * state.velocity)
                      .norm() < tol &&
              (point(odom.twist.twist.angular) - f.x.gyro).norm() < tol,
          "twist must use child axes");
    for (int i = 0; i < 6; ++i)
      check(odom.pose.covariance[7 * i] >= 1e6 &&
                odom.twist.covariance[7 * i] >= 1e6,
            "unknown covariance");
  }

 private:
  Policy policy_;
  Odometry core_;
  std::uint64_t offset_ = 0, resets_ = 0, received_ = 0;
  std::uint64_t gaps_ = 0, invalid_ = 0, late_ = 0;
  std::string reason_;
};

}  // namespace hsio::bridge::test
