// Copyright 2026 HSIO contributors
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>

namespace hsio {

using Vector = Eigen::Vector3d;
using Rotation = Eigen::Quaterniond;
using Time = std::int64_t;
constexpr Time kSecond = 1000000000;
constexpr Time kGap = kSecond / 10;
constexpr double kGravity = 9.80665;

struct Sample {
  Time time = 0;
  Vector gyro = Vector::Zero();   // rad/s, sensor axes
  Vector force = Vector::Zero();  // specific force, m/s^2
};

struct Pose {
  Vector position = Vector::Zero();
  Rotation orientation = Rotation::Identity();  // sensor to local odom
};

enum class Policy { Hold, Strapdown };
enum class Event { Invalid, Late, Gap, Warming, Ready, Updated };

struct State {
  Pose pose;
  Vector velocity = Vector::Zero();  // odom axes
  Time time = 0;
  std::uint64_t segment = 0;
  bool ready = false;
  bool uncertain_start = false;
};

// Public inputs deliberately exclude sequence identity, reference and clock
// epoch metadata. One instance owns all state for one independent stream.
class Odometry {
 public:
  explicit Odometry(Policy policy) : policy_(policy) {}
  Event push(const Sample& sample);
  const State& state() const { return state_; }

 private:
  void propagate(const Sample& sample);
  Policy policy_;
  State state_;
  Sample previous_;
  Time start_ = 0;
  std::uint64_t samples_ = 0;
  Vector mean_force_ = Vector::Zero();
  double force_scatter_ = 0.0;
};

Rotation increment(const Vector& angle);
Pose interpolate(const Pose& a, const Pose& b, double fraction);

}  // namespace hsio
