// Copyright 2026 HSIO contributors
#include "hsio/odometry.hpp"

#include <cmath>

namespace hsio {

Rotation increment(const Vector& angle) {
  const double magnitude = angle.norm();
  if (magnitude < 1e-12) {
    return Rotation(1.0, angle.x() / 2, angle.y() / 2, angle.z() / 2)
        .normalized();
  }
  return Rotation(Eigen::AngleAxisd(magnitude, angle / magnitude));
}

Pose interpolate(const Pose& a, const Pose& b, double fraction) {
  return {a.position + fraction * (b.position - a.position),
          a.orientation.slerp(fraction, b.orientation).normalized()};
}

Event Odometry::push(const Sample& sample) {
  if (sample.time < 0 || !sample.force.allFinite() ||
      !sample.gyro.allFinite() || sample.force.norm() > 1e4 ||
      sample.gyro.norm() > 1e3) {
    return Event::Invalid;
  }
  if (samples_ && sample.time <= previous_.time) return Event::Late;
  const bool gap = samples_ && sample.time - previous_.time > kGap;
  if (!samples_ || gap) {
    const auto id = state_.segment + 1;
    state_ = State{};
    state_.segment = id;
    start_ = sample.time;
    samples_ = 0;
    mean_force_.setZero();
    force_scatter_ = 0;
  }
  ++samples_;
  Event event = gap ? Event::Gap : Event::Warming;
  if (state_.ready) {
    if (policy_ != Policy::Hold) propagate(sample);
    event = Event::Updated;
  } else {
    const Vector delta = sample.force - mean_force_;
    mean_force_ += delta / static_cast<double>(samples_);
    force_scatter_ += delta.dot(sample.force - mean_force_);
    if (sample.time - start_ >= kSecond) {
      const double magnitude = mean_force_.norm();
      state_.uncertain_start = std::abs(magnitude - kGravity) > 0.5 ||
                               force_scatter_ / samples_ > 0.25;
      if (magnitude > 1e-6) {
        state_.pose.orientation =
            Rotation::FromTwoVectors(mean_force_, Vector::UnitZ()).normalized();
      }
      state_.ready = true;
      event = Event::Ready;
    }
  }
  state_.time = sample.time;
  previous_ = sample;
  return event;
}

void Odometry::propagate(const Sample& sample) {
  const double dt = static_cast<double>(sample.time - previous_.time) / kSecond;
  const Vector angle = 0.5 * dt * (previous_.gyro + sample.gyro);
  auto& pose = state_.pose;
  const Rotation half = increment(angle * 0.5);
  const Rotation mid = pose.orientation * half;
  const Vector specific = 0.5 * (previous_.force + sample.force);
  const Vector acceleration = mid * specific - kGravity * Vector::UnitZ();
  pose.orientation = (mid * half).normalized();
  pose.position += dt * (state_.velocity + 0.5 * dt * acceleration);
  state_.velocity += dt * acceleration;
}

}  // namespace hsio
