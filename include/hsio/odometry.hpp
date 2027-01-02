// Copyright 2026 HSIO contributors
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <optional>
#include <string_view>

#include "hsio/bias.hpp"
#include "hsio/impulse.hpp"
#include "hsio/turn.hpp"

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

enum class Policy {
  Hold,
  Strapdown,
  ForceReference,
  BoundedTilt,
  RecoverTilt,
  VelocityHistory,
  DirectionalMemory,
  ImpulseMemory,
  CoordinatedTurn,
  StableHistory,
  TransportBias,
  TurnCompensation,
  CompoundTurn,
  AdaptiveAxis,
  TransportSpeed
};

struct PolicyChoice {
  const char* name;
  Policy policy;
};
inline constexpr PolicyChoice kDefaultPolicy{"c3", Policy::CoordinatedTurn};
inline constexpr PolicyChoice kPolicyChoices[]{
    {"b0",              Policy::Hold},
    {"b1",         Policy::Strapdown},
    {"f2",    Policy::ForceReference},
    {"t2",       Policy::BoundedTilt},
    {"t3",       Policy::RecoverTilt},
    {"v1",   Policy::VelocityHistory},
    {"v3", Policy::DirectionalMemory},
    {"p1",     Policy::ImpulseMemory},
    kDefaultPolicy,
    {"d2",     Policy::StableHistory},
    {"g2",     Policy::TransportBias},
    {"g3",  Policy::TurnCompensation},
    {"c5",      Policy::CompoundTurn},
    {"c6",      Policy::AdaptiveAxis},
    {"c8",    Policy::TransportSpeed}
};

std::optional<Policy> parsePolicy(std::string_view name);
enum class Event { Invalid, Late, Gap, Warming, Ready, Updated };

struct State {
  Pose pose;
  detail::TurnEvidence turn;
  Vector gyro_bias = Vector::Zero();    // applied, rad/s, sensor axes
  Vector centripetal = Vector::Zero();  // removed before bias fit, m/s^2
  bool impulse_active = false;
  const char* impulse_event = "";         // static event names only
  Vector unconstrained = Vector::Zero();  // velocity before attenuation
  double velocity_gain = 1.;
  double history_excess = 0.;  // persistent speed beyond allowance, m/s
  bool history_limited = false;
  double cross_variance = 0.;        // multi-axis variation, (m/s^2)^2
  double short_weight = 0.;          // fraction from the leaking integrator
  Vector velocity = Vector::Zero();  // odom axes
  Vector force_reference = Vector::Zero();  // slow component in odom, m/s^2
  Vector correction = Vector::Zero();  // delta-v relative to propagation, m/s
  double tilt_requested = 0;  // rad, before the angular increment limit
  double tilt_applied = 0;    // rad
  double tilt_recovery = 0;   // extra agreement from stable body force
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
  double trackGravity(const Vector& force, double dt);
  void attenuate(double gain, const Vector& dv);
  void blend(double dt, double gain, const Vector& force, const Vector& delta);
  Policy policy_;
  detail::Impulse impulse_;
  detail::Turn turn_;
  detail::TransverseBias bias_;
  Vector prior_velocity_ = Vector::Zero();
  State state_;
  Sample previous_;
  Time start_ = 0;
  std::uint64_t samples_ = 0;
  Vector mean_force_ = Vector::Zero();
  Vector recent_ = Vector::Zero(), persistent_ = Vector::Zero();
  Vector fast_force_ = Vector::Zero();
  Eigen::Matrix3d scatter_ = Eigen::Matrix3d::Zero();
  double force_scatter_ = 0.0;
};

Rotation increment(const Vector& angle);
Pose interpolate(const Pose& a, const Pose& b, double fraction);

}  // namespace hsio
