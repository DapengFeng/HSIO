// Copyright 2026 HSIO contributors
#include "hsio/impulse.hpp"

#include <cmath>

#include "hsio/odometry.hpp"

namespace hsio::detail {
namespace {

constexpr double kNoise = 0.01 * kGravity;
constexpr double kBlock = 0.1;
constexpr double kMaxRate = 0.15;

}  // namespace

void Impulse::start(const Vec& reference, bool quiet) {
  *this = Impulse{};
  anchor_ = reference;
  armed_ = quiet;
}

void Impulse::reject(const char* reason) {
  if (active_ || duration_ > 0.) event_ = reason;
  active_ = armed_ = false;
  sum_.setZero();
  length_ = duration_ = 0.;
  quiet_ = 0;
}

void Impulse::finishBlock() {
  const Vec mean = block_ / elapsed_;
  if (turn_ > elapsed_ * kMaxRate) {
    reject("pulse_rotation");
    anchor_ = mean;
    return;
  }
  const Vec delta = mean - anchor_;
  const double residual = delta.norm();
  if (!armed_) {
    quiet_ = residual <= kNoise ? quiet_ + 1 : 0;
    if (quiet_ >= 5) {
      armed_ = true;
      quiet_ = 0;
    }
    anchor_ += 0.5 * delta;
    return;
  }

  if (duration_ == 0.) {
    if (residual <= 3. * kNoise) {
      anchor_ += 0.2 * delta;
      return;
    }
    if (!active_) held_ = initial_;
    event_ = "pulse_start";
  }
  duration_ += elapsed_;
  length_ += elapsed_ * residual;
  sum_ += elapsed_ * delta;
  quiet_ = residual <= kNoise ? quiet_ + 1 : 0;
  if (duration_ > 4. + 1e-10) {
    reject("pulse_timeout");
  } else if (quiet_ >= 2) {
    const double magnitude = sum_.norm();
    if (magnitude < 0.3 || magnitude < 0.9 * length_) {
      reject("pulse_inconsistent");
      return;
    }
    held_ += sum_;
    active_ = true;
    event_ = "pulse_confirm";
    length_ = duration_ = 0.;
    quiet_ = 0;
    sum_.setZero();
  }
}

std::optional<Impulse::Vec> Impulse::update(const Vec& force,
                                            double turn,
                                            double dt,
                                            const Vec& previous_speed) {
  event_ = "";
  if (elapsed_ == 0.) initial_ = previous_speed;
  elapsed_ += dt;
  turn_ += turn;
  block_ += dt * force;
  if (elapsed_ + 1e-12 >= kBlock) {
    finishBlock();
    block_.setZero();
    elapsed_ = turn_ = 0.;
  }
  if (!active_) return {};
  // Include the partial block once a second maneuver is under way.
  // Previously emitted estimates are never revised.
  if (duration_ > 0.) return held_ + sum_ + (block_ - elapsed_ * anchor_);
  return held_;
}

}  // namespace hsio::detail
