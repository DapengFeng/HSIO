// Copyright 2026 HSIO contributors
#include "hsio/bias.hpp"

#include <algorithm>
#include <cmath>

#include "hsio/odometry.hpp"

namespace hsio::detail {
namespace {
using Matrix = Eigen::Matrix3d;

// The input bias lives in fixed sensor axes. Only the output (each
// column of the response) is transported into the new frame.
Matrix response(const Vector& force) {
  Matrix c;
  c << 0., force.z(), -force.y(), -force.z(), 0., force.x(), force.y(),
      -force.x(), 0.;
  return c / kGravity;
}

template <class T>
void smooth(
    const T& sample, const Matrix& rotation, double gain, T* first, T* second) {
  const T a = rotation * (*first);
  const T b = rotation * (*second);
  *first = a + gain * (sample - a);
  *second = b + gain * (*first - b);
}

Vector solve(const Matrix& model, const Vector& gravity, const Vector& rate) {
  if (std::abs(gravity.norm() - kGravity) > 1.) return Vector::Zero();
  const Vector n = gravity.normalized();
  const Matrix c = (Matrix::Identity() - n * n.transpose()) * model;
  const Matrix gram = c * c.transpose();
  // Rank at most two. The nonzero eigenvalues have sum s and product p.
  // Invert only on that plane, and reject a noise gain greater than two.
  const double s = gram.trace();
  const double p = 0.5 * (s * s - gram.squaredNorm());
  const double smaller = 0.5 * (s - std::sqrt(std::max(0., s * s - 4. * p)));
  if (smaller < 0.25) return Vector::Zero();
  return c.transpose() * (s * rate - gram * rate) / (p * kGravity);
}
}  // namespace

Vector TransverseBias::update(const Vector& previous,
                              const Vector& force,
                              const Vector& angle,
                              double dt) {
  // Transport the last force with the raw gyro. With gravity alone, the
  // residual rate is approximately b x f in instantaneous sensor axes.
  if (age_ == 0.) force_ = smooth_ = previous;
  age_ += dt;
  const Matrix rotation = increment(-angle).toRotationMatrix();
  const Vector rate = (force - rotation * previous) / dt;
  const double gain = -std::expm1(-dt);
  smooth(force, rotation, gain, &force_, &smooth_);
  smooth(rate, rotation, gain, &rate_, &residual_);
  smooth(response(force), rotation, gain, &response_, &model_);
  Vector observation = solve(model_, smooth_, residual_);
  const double speed = observation.norm();
  if (speed > 0.1) observation *= 0.1 / speed;
  bias_ += -std::expm1(-dt / 5.) * (observation - bias_);
  const double strength = bias_.norm();
  if (age_ < 5. || strength <= 0.02) return Vector::Zero();
  const double weight = std::min(1., (strength - 0.02) / 0.02);
  return std::min(weight, angle.norm() / (dt * strength)) * bias_;
}

}  // namespace hsio::detail
