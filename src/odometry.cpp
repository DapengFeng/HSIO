// Copyright 2026 HSIO contributors
#include "hsio/odometry.hpp"

#include <algorithm>
#include <cmath>

namespace hsio {
namespace {

constexpr double kReferenceTime = 10.;  // seconds

// Tilt is only partially observable. A varying specific force alone cannot
// turn the estimate. Never add a rotation about the local vertical.
Rotation tiltStep(const Vector& observed,
                  const Vector& turn,
                  double dt,
                  double limit,
                  State* state) {
  const double norm = observed.norm();
  const double mismatch = std::abs(norm - state->force_reference.norm());
  const double agreement = std::max(0., 1. - mismatch / (0.01 * kGravity));
  const double trust = agreement * std::max(0., 1. - std::abs(norm - kGravity));
  const Vector axis = observed.cross(Vector::UnitZ());
  const double length = axis.norm();
  state->tilt_requested = 0.;
  state->tilt_applied = 0.;
  if (trust == 0. || length < 1e-12) return Rotation::Identity();
  const double angle = std::atan2(length, observed.z());
  state->tilt_requested = -std::expm1(-dt / 0.5) * angle * trust;
  state->tilt_applied =
      std::min(state->tilt_requested, limit * turn.head<2>().norm());
  return increment((0.5 * state->tilt_applied / length) * axis);
}

}  // namespace

std::optional<Policy> parsePolicy(std::string_view name) {
  if (name == "b0") return Policy::Hold;
  if (name == "b1") return Policy::Strapdown;
  if (name == "f2") return Policy::ForceReference;
  if (name == "t2") return Policy::BoundedTilt;
  if (name == "t3") return Policy::RecoverTilt;
  if (name == "v1") return Policy::VelocityHistory;
  if (name == "v3") return Policy::DirectionalMemory;
  if (name == "p1") return Policy::ImpulseMemory;
  if (name == "c2") return Policy::CoordinatedTurn;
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
    recent_.setZero();
    persistent_.setZero();
    scatter_.setZero();
    fast_force_.setZero();
    turn_ = detail::Turn{};
    prior_velocity_.setZero();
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
      if (policy_ != Policy::Hold && policy_ != Policy::Strapdown) {
        state_.force_reference = state_.pose.orientation * mean_force_;
        fast_force_ = state_.force_reference;
        if (policy_ == Policy::ImpulseMemory ||
            policy_ == Policy::CoordinatedTurn)
          impulse_.start(fast_force_, force_scatter_ / samples_ <= 0.25);
      }
      state_.ready = true;
      event = Event::Ready;
    }
  }
  state_.time = sample.time;
  previous_ = sample;
  return event;
}

void Odometry::attenuate(double gain, const Vector& dv) {
  // Persistent, collinear velocity can be the accumulated result of a
  // force-reference error. This also discounts genuine long coasts.
  auto& u = state_.unconstrained;
  u += dv;
  recent_ += gain * (u - recent_);
  persistent_ += gain * (recent_ - persistent_);
  const double ratio =
      std::max(0., u.dot(persistent_)) / std::max(1e-18, u.squaredNorm());
  const double scaled = ratio / 0.2;
  state_.velocity_gain = 1. / (1. + scaled * scaled);
  state_.velocity = state_.velocity_gain * u;
}

void Odometry::blend(double dt,
                     double gain,
                     const Vector& force,
                     const Vector& delta) {
  // delta uses the PRIOR mean. Update the centered covariance with the
  // same weight as the slow force, preserving its positive semidefiniteness.
  scatter_ += gain * (delta * delta.transpose());
  scatter_ *= 1. - gain;
  const double trace = scatter_.trace();
  // Sum of pairwise eigenvalue products divided by their sum. A force
  // change along a single direction contributes no cross-axis variance.
  const double cross =
      trace > 0. ? std::max(0., (trace * trace - scatter_.squaredNorm()) /
                                    (2. * trace))
                 : 0.;
  constexpr double noise = 0.01 * kGravity;
  state_.cross_variance = cross;
  state_.short_weight = cross / (cross + noise * noise);
  // Vibration alone does not invalidate inertial motion. The integral
  // before attenuation is exactly T * (current mean - initial mean).
  const double drift = state_.unconstrained.norm() / kReferenceTime;
  const double excess = std::max(0., drift / noise - 3.);
  const double energy = excess * excess;
  state_.short_weight *= energy / (1. + energy);

  constexpr double fast = 0.5;
  constexpr double slow = kReferenceTime;
  fast_force_ += -std::expm1(-dt / fast) * (force - fast_force_);
  const Vector velocity =
      (fast * slow / (slow - fast)) * (fast_force_ - state_.force_reference);
  state_.velocity += state_.short_weight * (velocity - state_.velocity);
}

void Odometry::propagate(const Sample& sample) {
  const double dt = static_cast<double>(sample.time - previous_.time) / kSecond;
  const Vector angle = 0.5 * dt * (previous_.gyro + sample.gyro);
  auto& pose = state_.pose;
  const Rotation half = increment(angle * 0.5);
  const Rotation mid = pose.orientation * half;
  const Vector specific = 0.5 * (previous_.force + sample.force);
  Vector force = mid * specific;
  const Vector acceleration = force - kGravity * Vector::UnitZ();
  pose.orientation = (mid * half).normalized();
  const bool turn = policy_ == Policy::CoordinatedTurn;
  const bool impulse = turn || policy_ == Policy::ImpulseMemory;
  const bool mix = impulse || policy_ == Policy::DirectionalMemory;
  const bool history = mix || policy_ == Policy::VelocityHistory;
  if (policy_ == Policy::BoundedTilt || policy_ == Policy::RecoverTilt ||
      history) {
    const double limit = policy_ == Policy::BoundedTilt ? 1. : 2.;
    const auto step = tiltStep(pose.orientation * sample.force, mid * angle, dt,
                               limit, &state_);
    pose.orientation = (step * step * pose.orientation).normalized();
    force = step * force;
  }
  if (policy_ != Policy::Strapdown) {
    // Estimate the slow part of the observed force in the gyro frame.
    // Hold the midpoint force for dt and integrate the residual exactly.
    // A real sustained acceleration can also enter this reference.
    // The HL-0004 impulse test requires over 75% speed after 2 s.
    constexpr double kSeconds = kReferenceTime;
    const double gain = -std::expm1(-dt / kSeconds);
    const Vector residual = force - state_.force_reference;
    const Vector dv = (kSeconds * gain) * residual;
    state_.force_reference += gain * residual;
    if (history) {
      const Vector before = state_.velocity;
      attenuate(gain, dv);
      if (mix) blend(dt, gain, force, residual);
      if (impulse) {
        const auto speed =
            impulse_.update(force, angle.norm(), dt, prior_velocity_);
        state_.impulse_event = impulse_.event();
        state_.impulse_active = speed.has_value();
        if (speed) state_.velocity = *speed;
        prior_velocity_ = state_.velocity;
      }
      if (turn) {
        turn_.update(sample.gyro, sample.force,
                     pose.orientation.conjugate() * Vector::UnitZ(), dt,
                     &state_.turn);
        state_.velocity = (1. - state_.turn.weight) * prior_velocity_ +
                          pose.orientation * state_.turn.body;
      }
      pose.position += (0.5 * dt) * (before + state_.velocity);
      state_.correction = state_.velocity - before - dt * acceleration;
      return;
    }
    pose.position +=
        dt * state_.velocity + (kSeconds * (dt - kSeconds * gain)) * residual;
    state_.velocity += dv;
    state_.unconstrained = state_.velocity;
    state_.correction = dv - dt * acceleration;
    return;
  }
  pose.position += dt * (state_.velocity + 0.5 * dt * acceleration);
  state_.velocity += dt * acceleration;
  state_.unconstrained = state_.velocity;
}

}  // namespace hsio
