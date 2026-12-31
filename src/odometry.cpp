// Copyright 2026 HSIO contributors
#include "hsio/odometry.hpp"

#include <cmath>

namespace hsio {

std::optional<Policy> parsePolicy(std::string_view name) {
  if (name == "b0") return Policy::Hold;
  if (name == "b1") return Policy::Strapdown;
  if (name == "f2") return Policy::ForceReference;
  return {};
}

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
      if (policy_ == Policy::ForceReference) {
        state_.force_reference = state_.pose.orientation * mean_force_;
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
  const Vector force = mid * specific;
  const Vector acceleration = force - kGravity * Vector::UnitZ();
  pose.orientation = (mid * half).normalized();
  if (policy_ == Policy::ForceReference) {
    // Estimate the slow part of the observed force in the gyro frame.
    // Hold the midpoint force for dt and integrate the residual exactly.
    // A real sustained acceleration can also enter this reference.
    // The HL-0004 impulse test requires over 75% speed after 2 s.
    constexpr double kSeconds = 10.0;
    const double gain = -std::expm1(-dt / kSeconds);
    const Vector residual = force - state_.force_reference;
    const Vector dv = (kSeconds * gain) * residual;
    pose.position +=
        dt * state_.velocity + (kSeconds * (dt - kSeconds * gain)) * residual;
    state_.velocity += dv;
    state_.force_reference += gain * residual;
    state_.correction = dv - dt * acceleration;
    return;
  }
  pose.position += dt * (state_.velocity + 0.5 * dt * acceleration);
  state_.velocity += dt * acceleration;
}

}  // namespace hsio
