// Copyright 2026 HSIO contributors
#pragma once

#include <Eigen/Core>
#include <optional>

namespace hsio::detail {

// Return to a previous force level corroborates a change in velocity.
// It provides no information about velocity before that maneuver.
class Impulse {
 public:
  using Vec = Eigen::Vector3d;
  void start(const Vec& reference, bool quiet);
  std::optional<Vec> update(const Vec& force,
                            double turn,
                            double dt,
                            const Vec& previous_speed);
  const char* event() const { return event_; }

 private:
  void finishBlock();
  void reject(const char* reason);
  Vec anchor_ = Vec::Zero(), initial_ = Vec::Zero(), held_ = Vec::Zero();
  Vec block_ = Vec::Zero(), sum_ = Vec::Zero();
  double elapsed_ = 0., turn_ = 0., duration_ = 0., length_ = 0.;
  int quiet_ = 0;
  bool armed_ = false, active_ = false;
  const char* event_ = "";
};

}  // namespace hsio::detail
