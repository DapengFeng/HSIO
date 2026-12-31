// Copyright 2026 HSIO contributors
#include "tools/reference.hpp"

#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {

void require(bool ok, const char* reason) {
  if (!ok) throw std::runtime_error(reason);
}

void testTies() {
  using hsio::evaluation::Reference;
  std::ostringstream data;
  for (int i = 0; i <= 1200; ++i) {
    data << 0.01 * i << " 0 0 0 0 0 0 1\n";
    if (i % 100 == 0) data << 0.01 * i << " 0 0 0.01 0 0 0 -1\n";
  }
  std::istringstream a(data.str()), b(data.str());
  Reference strict, checked;
  strict.read(&a, false);
  checked.read(&b, true);
  hsio::Pose x;
  require(strict.at(0, &x) != strict.at(10 * hsio::kSecond, &x),
          "strict ties must split the trace");
  require(checked.at(0, &x) == 0 && checked.at(10 * hsio::kSecond, &x) == 0 &&
              x.position.isZero() && checked.coalesced == 13,
          "consistent quantized ties lost continuous support");
}

void testBoundary(const std::string& middle, bool conflict) {
  const std::string start = "1 0 0 0 0 0 0 1\n1.05 0 0 0 0 0 0 1\n";
  std::istringstream stream(start + middle +
                            "\n1.1 0 0 0 0 0 0 1\n"
                            "1.5 0 0 0 0 0 0 1\n");
  hsio::evaluation::Reference checked;
  checked.read(&stream, true);
  const auto ms = hsio::kSecond / 1000;
  hsio::Pose p;
  require(!checked.at(1075 * ms, &p) && !checked.at(1200 * ms, &p),
          "interpolation crossed a boundary");
  require(checked.at(1000 * ms, &p) == 0 && checked.at(1100 * ms, &p) == 1 &&
              checked.at(1500 * ms, &p) == 2,
          "bad segment count");
  require(checked.at(1050 * ms, &p).has_value() != conflict,
          "wrong handling of disputed timestamp");
  require(!checked.at(999 * ms, &p) && !checked.at(1501 * ms, &p),
          "reference extrapolated");
}

}  // namespace

int main() {
  try {
    testTies();
    testBoundary("1.05 0 0 0.06 0 0 0 1", true);
    testBoundary("1.05 0 0 0 0 0 0.05 0.998749", true);
    testBoundary("1.01 0 0 0 0 0 0 1", false);
    testBoundary("invalid", false);
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
