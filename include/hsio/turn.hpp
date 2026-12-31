// Copyright 2026 HSIO contributors
#pragma once

#include <Eigen/Core>

namespace hsio::detail {

struct TurnEvidence {
  Eigen::Vector3d body = Eigen::Vector3d::Zero();  // weighted velocity, m/s
  double weight = 0.;
  double coherence = 0.;
  bool full_rank = false;
  double axis_step = 0.;         // tangent step before normalization
  double speed_correction = 0.;  // adjustment to refresh target, m/s
  bool available = false;
  bool carrying = false;
  const char* reason = "turn_off";
};

// Centered body-frame moments. No preferred axis or installation metadata.
class Turn {
 public:
  enum class Model { Single, Compound, Adaptive, Transport };
  explicit Turn(Model model = Model::Single) : model_(model) {}

  void update(const Eigen::Vector3d& gyro,
              const Eigen::Vector3d& force,
              const Eigen::Vector3d& angle,
              double dt,
              TurnEvidence* evidence);

 private:
  using Vec = Eigen::Vector3d;
  Model model_;
  const char* estimate(TurnEvidence* evidence, Vec* speed) const;
  void carry(double delta, double dt, TurnEvidence* evidence, Vec* speed);
  void transport(const Vec& delta, const Vec& dw, double gain);
  Vec mean_shift_ = Vec::Zero(), cross_shift_ = Vec::Zero();
  Vec axis_ = Vec::Zero();
  double qualified_ = 0., conflict_ = 0., longitudinal_ = 0.;
  Vec rest_ = Vec::Zero();
  Vec gyro_ = Vec::Zero(), force_ = Vec::Zero();
  Vec mean_gyro_ = Vec::Zero(), mean_force_ = Vec::Zero();
  Vec cross_ = Vec::Zero();
  Eigen::Matrix3d covariance_ = Eigen::Matrix3d::Zero();
  double variance_ = 0., age_ = 0.;
};

}  // namespace hsio::detail
