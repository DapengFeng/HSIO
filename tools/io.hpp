// Copyright 2026 HSIO contributors
#pragma once

#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "hsio/odometry.hpp"

namespace hsio::io {

namespace fs = std::filesystem;
constexpr Time kGridStart = 2 * kSecond;
constexpr Time kRefGap = kSecond / 5;

struct Args {
  Args(int argc, char** argv);
  std::string take(const std::string& name, const std::string& fallback = "");
  void finish() const;
  fs::path root();
  std::map<std::string, std::string> values;
};

struct TimedPose {
  Time time = 0;
  Pose pose;
};

struct Span {
  Time first = 0;
  Time last = 0;
};

std::ifstream input(const fs::path& path);
std::ofstream output(const fs::path& path);
std::string digest(const fs::path& path);
bool readSample(const std::string& line, Sample* sample);
bool readPose(const std::string& line, TimedPose* pose);
void writePose(std::ostream* out, Time time, const Pose& pose);
bool safeName(const std::string& name);
void validateSplit(const std::string& name);
void outsideDataset(const fs::path& root, const fs::path& output);
std::vector<std::string> split(const std::string& line, char separator);
double quantile(std::vector<double> sorted, double fraction);

}  // namespace hsio::io
