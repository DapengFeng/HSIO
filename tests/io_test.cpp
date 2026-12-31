// Copyright 2026 HSIO contributors
#include "tools/io.hpp"

#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace {
void check(bool ok) {
  if (!ok) throw std::runtime_error("TIO contract violation");
}
}  // namespace

void runTests() {
  hsio::Sample x;
  check(hsio::io::readSample("1700000000.000000013 1 2 3 4 5 6\r", &x));
  check(x.time == 1700000000000000013LL && x.gyro.x() == 1 && x.force.z() == 6);
  check(hsio::io::readSample("1.0e+09\t0 0 0 0 0 9.8", &x));
  check(!hsio::io::readSample("100 1 2 3 4 5", &x));
  check(!hsio::io::readSample("100 1 2 3 4 5 6 7", &x));
  check(!hsio::io::readSample("100 1 2 3 nan 5 6", &x));
  check(!hsio::io::readSample("100 1 2 3 inf 5 6", &x));
  check(!hsio::io::readSample("-1 0 0 0 0 0 0", &x));

  hsio::io::TimedPose p, back;
  check(!hsio::io::readPose("1 2 3 4 0 0 0 0", &p));
  check(hsio::io::readPose("1.000000005 2 3 4 0.6 0 0 0.8", &p));
  check(p.pose.orientation.w() == 0.8 && p.pose.orientation.x() == 0.6);
  std::ostringstream stream;
  stream << std::setprecision(17);
  hsio::io::writePose(&stream, p.time, p.pose);
  check(hsio::io::readPose(stream.str().substr(0, stream.str().size() - 1),
                           &back));
  check(back.time == p.time && p.time == 1000000005);
  check((p.pose.position - back.pose.position).isZero());
  check(p.pose.orientation.angularDistance(back.pose.orientation) < 1e-12);
  check(!hsio::io::safeName("..") && !hsio::io::safeName("a/../b"));
}

int main() {
  try {
    runTests();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
