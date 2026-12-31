// Copyright 2026 HSIO contributors
#include "hsio/turn.hpp"

#include <Eigen/LU>
#include <cmath>

#include "hsio/odometry.hpp"

namespace hsio::detail {

const char* Turn::estimate(TurnEvidence* evidence, Vec* speed) const {
  const double power = covariance_.trace();
  evidence->full_rank = false;
  evidence->coherence = power * variance_ > 1e-18
                            ? cross_.squaredNorm() / (power * variance_)
                            : 0.;
  if (age_ < 1.) return "turn_warmup";
  if (power <= 0.015 * 0.015) return "turn_unexcited";
  if (power + mean_gyro_.squaredNorm() >= 0.6 * 0.6) return "turn_rate";
  const double magnitude = mean_force_.norm();
  // With one dominant turn axis, the speed parallel to it is not
  // observable. Retain the original minimum-norm approximation.
  Vec candidate = cross_ / power;
  if (covariance_.squaredNorm() <= 0.8 * power * power) {
    if (model_ == Model::Single || magnitude >= 0.25 * kGravity)
      return "turn_mixed_axes";
    // For df = dw x u, the normal matrix is E[|dw|^2 I - dw dw'].
    // Here lambda_max(C) <= sqrt(0.8) * power, so condition < 10.
    const Eigen::Matrix3d normal =
        power * Eigen::Matrix3d::Identity() - covariance_;
    candidate = normal.inverse() * cross_;
    evidence->full_rank = true;
    evidence->coherence =
        variance_ > 1e-18 ? candidate.dot(cross_) / variance_ : 0.;
  }
  if (magnitude >= 0.75 * kGravity && magnitude <= 1.25 * kGravity) {
    // A changing tilt could otherwise turn gravity into a speed estimate.
    const Vec axis = mean_force_ / magnitude;
    if (axis.dot(covariance_ * axis) <= 0.85 * power) return "turn_tilt";
  } else if (magnitude >= 0.25 * kGravity) {
    return "turn_gravity";
  }
  if (evidence->coherence <= 0.4) return "turn_incoherent";
  if (candidate.squaredNorm() < 1. || candidate.squaredNorm() > 45. * 45.)
    return "turn_speed";
  *speed = candidate;
  evidence->available = true;
  return "turn_observed";
}

void Turn::carry(const Vec& force,
                 const Vec& angle,
                 double dt,
                 TurnEvidence* evidence,
                 Vec* speed) {
  if (!evidence->carrying) {
    qualified_ =
        evidence->available && speed->norm() >= 3. ? qualified_ + dt : 0.;
    if (qualified_ < 1.) return;
    axis_ = speed->normalized();
    longitudinal_ = speed->norm();
    // The alignment test in estimate() ensures the axis projection is
    // nonzero for gravity-bearing input. Retain its physical sign.
    rest_.setZero();
    if (mean_force_.norm() >= 0.75 * kGravity)
      rest_ = kGravity * (covariance_ * mean_force_).normalized();
    conflict_ = 0.;
    evidence->carrying = true;
    evidence->reason = "turn_acquired";
    return;
  }

  // Keep the sign of integrated motion, including a genuine reversal.
  rest_ = increment(-angle) * rest_;
  const Vec specific = force_ - rest_;
  const double along = specific.dot(axis_);
  longitudinal_ += dt * (force - rest_).dot(axis_);
  const Vec lateral = specific - along * axis_;
  const Vec expected = gyro_.cross(axis_ * longitudinal_);
  conflict_ = (lateral - expected).norm() > 1. ? conflict_ + dt : 0.;
  if (conflict_ >= 0.5 || gyro_.norm() > 0.6 || std::abs(longitudinal_) > 45.) {
    qualified_ = 0.;
    evidence->carrying = false;
    evidence->available = false;
    evidence->reason = "turn_conflict";
    speed->setZero();
    return;
  }
  if (evidence->available && std::abs(along) < 0.3) {
    if (model_ == Model::Adaptive && speed->squaredNorm() >= 9.) {
      // Project the gradient of 0.5 * (d dot axis)^2 onto the unit
      // sphere. Reversing d leaves the correction unchanged.
      const Vec d = speed->normalized();
      const double dot = axis_.dot(d);
      const Vec step = -std::expm1(-dt / 8.) * dot * (d - dot * axis_);
      evidence->axis_step = step.norm();
      axis_ = (axis_ + step).normalized();
    }
    longitudinal_ +=
        -std::expm1(-dt / 0.5) * (speed->dot(axis_) - longitudinal_);
    evidence->reason = "turn_refresh";
  } else {
    evidence->reason = "turn_carry";
  }
  *speed = longitudinal_ * axis_;
  evidence->available = true;
}

void Turn::update(const Vec& gyro,
                  const Vec& force,
                  const Vec& angle,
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
  evidence->axis_step = 0.;
  evidence->available = false;
  evidence->reason = estimate(evidence, &speed);
  carry(force, angle, dt, evidence, &speed);
  const double blend = -std::expm1(-dt / 0.5);
  evidence->weight +=
      blend * (static_cast<double>(evidence->available) - evidence->weight);
  evidence->body += blend * (speed - evidence->body);
  if (!evidence->available && evidence->weight < 1e-15) {
    evidence->weight = 0.;
    evidence->body.setZero();
  }
}

}  // namespace hsio::detail
