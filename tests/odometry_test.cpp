// Copyright 2026 HSIO contributors
#include "hsio/odometry.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {

using hsio::Event;
using hsio::kGravity;
using hsio::kSecond;
using hsio::Odometry;
using hsio::Policy;
using hsio::Rotation;
using hsio::Sample;
using hsio::Time;
using hsio::Vector;

constexpr Time kStep = kSecond / 200;

void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

Sample still(Time time) {
  return {time, Vector::Zero(), kGravity * Vector::UnitZ()};
}

void initialization() {
  for (int axis = 0; axis != 3; ++axis) {
    for (int sign : {-1, 1}) {
      Odometry odom(Policy::Strapdown);
      const Vector f = sign * kGravity * Vector::Unit(axis);
      for (int i = 0; i <= 1000; ++i) {
        odom.push({i * kStep, Vector::Zero(), f});
        check(odom.state().ready == (i >= 200), "wrong warm-up");
      }
      const auto& s = odom.state();
      check(s.pose.position.norm() < 1e-9, "gravity sign");
      check(!s.uncertain_start && s.velocity.norm() < 1e-9, "rest drift");
    }
  }
}

void motion() {
  Odometry odom(Policy::Strapdown);
  Odometry hold(Policy::Hold);
  for (int i = 0; i <= 600; ++i) {
    auto x = still(i * kStep);
    if (i > 200) x.force.x() = 2.0;
    odom.push(x);
    hold.push(x);
  }
  check(std::abs(odom.state().velocity.x() - 3.995) < 1e-10, "velocity");
  check(std::abs(odom.state().pose.position.x() - 3.9900125) < 1e-10,
        "midpoint position");
  check(hold.state().pose.position.norm() == 0.0, "hold");
  // A low-dynamic interval is not a zero-velocity measurement.
  for (int i = 601; i <= 1000; ++i) odom.push(still(i * kStep));
  check(std::abs(odom.state().velocity.x() - 4.0) < 1e-10, "coasting");
  check(odom.state().pose.position.x() > 11.9, "coasting displacement");
}

void timestampRules() {
  constexpr Time epoch = 1700000000 * kSecond;
  Odometry a(Policy::Strapdown);
  Odometry b(Policy::Strapdown);
  for (int i = 0; i < 500; ++i) {
    Sample sample = still(i * kStep);
    sample.gyro.z() = 0.5;
    a.push(sample);
    sample.time += epoch;
    b.push(sample);
    sample.force.x() = 123;
    check(b.push(sample) == Event::Late, "duplicate");
    --sample.time;
    check(b.push(sample) == Event::Late, "backwards");
    sample.time += kStep;
    sample.gyro.x() = std::numeric_limits<double>::quiet_NaN();
    check(b.push(sample) == Event::Invalid, "non-finite");
    check(b.state().time - epoch == a.state().time, "rejected clock change");
    check(a.state().pose.position == b.state().pose.position, "contamination");
    check(a.state().pose.orientation.angularDistance(
              b.state().pose.orientation) < 1e-14,
          "epoch dependence");
  }
  const Rotation expected = hsio::increment(0.7475 * Vector::UnitZ());
  check(a.state().pose.orientation.angularDistance(expected) < 1e-10,
        "yaw propagation");
  check(a.push(still(a.state().time + hsio::kGap)) == Event::Updated,
        "gap boundary");
  check(a.push(still(a.state().time + hsio::kGap + 1)) == Event::Gap,
        "gap ignored");
  check(!a.state().ready && a.state().segment == 2, "segment reset");
  check(a.state().velocity.isZero() && a.state().pose.position.isZero(),
        "state reset");
}

}  // namespace

int main() {
  try {
    initialization();
    motion();
    timestampRules();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  std::cout << "Initialization, motion, time and reset checks passed\n";
}
