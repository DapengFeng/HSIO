// Copyright 2026 HSIO contributors
#include "hsio/turn.hpp"

#include <cmath>

#include "hsio/odometry.hpp"

namespace hsio::detail {

const char* Turn::estimate(TurnEvidence* evidence, Vec* speed) const {
  const double power = covariance_.trace();
  evidence->coherence = power * variance_ > 1e-18
                            ? cross_.squaredNorm() / (power * variance_)
                            : 0.;
  if (age_ < 1.) return "turn_warmup";
  if (power <= 0.015 * 0.015) return "turn_unexcited";
  if (power + mean_gyro_.squaredNorm() >= 0.6 * 0.6) return "turn_rate";
  if (covariance_.squaredNorm() <= 0.8 * power * power)
    return "turn_mixed_axes";
  const double magnitude = mean_force_.norm();
  if (magnitude >= 0.75 * kGravity && magnitude <= 1.25 * kGravity) {
    // A changing tilt could otherwise turn gravity into a speed estimate.
    const Vec axis = mean_force_ / magnitude;
    if (axis.dot(covariance_ * axis) <= 0.85 * power) return "turn_tilt";
  } else if (magnitude >= 0.25 * kGravity) {
    return "turn_gravity";
  }
  if (evidence->coherence <= 0.4) return "turn_incoherent";
  // If f - mean(f) = (w - mean(w)) x u and u is perpendicular to
  // a dominant turn axis, -E[dw x df] / E[|dw|^2] recovers u.
  const Vec candidate = cross_ / power;
  if (candidate.squaredNorm() < 1. || candidate.squaredNorm() > 45. * 45.)
    return "turn_speed";
  *speed = candidate;
  evidence->available = true;
  return "turn_observed";
}

void Turn::update(const Vec& gyro,
                  const Vec& force,
                  double dt,
                  TurnEvidence* evidence) {
  if (age_ == 0.) {
    gyro_ = mean_gyro_ = gyro;
    force_ = mean_force_ = force;
  }
  age_ += dt;
  const double smooth = -std::expm1(-dt / 0.25);
  gyro_ += smooth * (gyro - gyro_);
  force_ += smooth * (force - force_);
  const double gain = -std::expm1(-dt / 8.);
  const Vec dw = gyro_ - mean_gyro_;
  const Vec df = force_ - mean_force_;
  mean_gyro_ += gain * dw;
  mean_force_ += gain * df;
  covariance_ += gain * (dw * dw.transpose());
  covariance_ *= 1. - gain;
  cross_ = (1. - gain) * (cross_ - gain * dw.cross(df));
  variance_ = (1. - gain) * (variance_ + gain * df.squaredNorm());

  Vec speed = Vec::Zero();
  evidence->available = false;
  evidence->reason = estimate(evidence, &speed);
  const double blend = -std::expm1(-dt / 0.5);
  evidence->weight +=
      blend * (static_cast<double>(evidence->available) - evidence->weight);
  evidence->body += blend * (speed - evidence->body);
}

}  // namespace hsio::detail
