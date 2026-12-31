// Copyright 2026 HSIO contributors
#include "hsio/bias.hpp"

#include <algorithm>
#include <cmath>

#include "hsio/odometry.hpp"

namespace hsio::detail {

Vector TransverseBias::update(const Vector& previous,
                              const Vector& force,
                              const Vector& angle,
                              double dt) {
  // Transport the last force with the raw gyro. With gravity alone, the
  // residual rate is approximately b x f in instantaneous sensor axes.
  if (age_ == 0.) force_ = smooth_ = previous;
  age_ += dt;
  const Vector change = force - increment(-angle) * previous;
  const double gain = -std::expm1(-dt);
  force_ += gain * (force - force_);
  smooth_ += gain * (force_ - smooth_);
  rate_ += gain * (change / dt - rate_);
  residual_ += gain * (rate_ - residual_);

  // Direct vector triple product. Rotation about gravity is not observed.
  Vector observation = Vector::Zero();
  if (std::abs(smooth_.norm() - kGravity) <= 1.) {
    observation = smooth_.cross(residual_) / smooth_.squaredNorm();
    const double speed = observation.norm();
    if (speed > 0.1) observation *= 0.1 / speed;
  }
  bias_ += -std::expm1(-dt / 5.) * (observation - bias_);
  const double strength = bias_.norm();
  if (age_ < 5. || strength <= 0.02) return Vector::Zero();
  const double weight = std::min(1., (strength - 0.02) / 0.02);
  return std::min(weight, angle.norm() / (dt * strength)) * bias_;
}

}  // namespace hsio::detail
