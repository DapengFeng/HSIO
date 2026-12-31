// Copyright 2026 HSIO contributors
#pragma once

#include <string>
#include <vector>

#include "hsio/odometry.hpp"

namespace hsio::evaluation {

struct Pair {
  Time time = 0;
  Pose reference;
  Pose estimate;
};

struct Errors {
  std::vector<double> translation;
  std::vector<double> degrees;
};

Errors relative(const std::vector<Pair>& pairs, int frames);
std::vector<double> absolute(const std::vector<Pair>& pairs);
std::string evoVersion();

}  // namespace hsio::evaluation
