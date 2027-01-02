// Copyright 2026 HSIO contributors
#pragma once

#include <algorithm>
#include <cmath>
#include <istream>
#include <optional>
#include <string>
#include <vector>

#include "tools/io.hpp"

namespace hsio::evaluation {

// Offline only. No rescheduling of sensor samples or reference rows.
class Reference {
 public:
  size_t invalid = 0, late = 0, breaks = 0, coalesced = 0, conflicts = 0;

  void read(std::istream* stream, bool checked) {
    std::string line;
    bool broken = false;
    Time high = -1;
    while (std::getline(*stream, line)) {
      io::TimedPose p;
      if (!io::readPose(line, &p)) {
        ++invalid;
        broken = true;
        continue;
      }
      if (p.time <= high) {
        ++late;
        if (checked && !broken && p.time == high) {
          if (consistent(poses_.back().pose, p.pose)) {
            ++coalesced;
            continue;
          }
          // Remove the disputed anchor, even at its exact timestamp.
          ++conflicts;
          poses_.pop_back();
          segments_.pop_back();
        }
        broken = true;
        continue;
      }
      high = p.time;
      if (!poses_.empty() &&
          (broken || p.time - poses_.back().time > io::kRefGap))
        ++breaks;
      broken = false;
      poses_.push_back(p);
      segments_.push_back(breaks);
    }
  }

  std::optional<size_t> at(Time t, Pose* value) const {
    const auto it = std::lower_bound(
        poses_.begin(), poses_.end(), t,
        [](const io::TimedPose& a, Time b) { return a.time < b; });
    if (it == poses_.end()) return {};
    const auto i = static_cast<size_t>(it - poses_.begin());
    if (it->time == t) {
      *value = it->pose;
      return segments_[i];
    }
    if (i == 0 || segments_[i - 1] != segments_[i]) return {};
    const auto& a = poses_[i - 1];
    const double u = static_cast<double>(t - a.time) / (it->time - a.time);
    *value = interpolate(a.pose, it->pose, u);
    return segments_[i];
  }

 private:
  static bool consistent(const Pose& a, const Pose& b) {
    return (a.position - b.position).norm() <= 0.05 &&
           a.orientation.angularDistance(b.orientation) <= std::acos(-1.) / 60;
  }

  std::vector<io::TimedPose> poses_;
  std::vector<size_t> segments_;
};

}  // namespace hsio::evaluation
