// Copyright 2026 HSIO contributors
#pragma once

#include <Eigen/Core>

namespace hsio::detail {

class TransverseBias {
 public:
  Eigen::Vector3d update(const Eigen::Vector3d& previous,
                         const Eigen::Vector3d& force,
                         const Eigen::Vector3d& angle,
                         double dt);

 private:
  using Vec = Eigen::Vector3d;
  Vec force_ = Vec::Zero(), smooth_ = Vec::Zero();
  Vec rate_ = Vec::Zero(), residual_ = Vec::Zero();
  Vec bias_ = Vec::Zero();
  double age_ = 0.;
};

}  // namespace hsio::detail
