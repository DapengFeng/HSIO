// Copyright 2026 HSIO contributors
#include <exception>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "ros/common/test_stream.hpp"

namespace hsio::bridge::test {

// Optional cross-environment check against the native, full-rate poses
// exported by the independently built core. No GT is consumed.
void matchNative(const char* imu, const char* native, const std::string& name) {
  std::ifstream raw(imu), expected(native);
  check(raw.good() && expected.good(), "missing sample or native file");
  Config cfg;
  cfg.policy = name;
  Bridge adapter(cfg);
  Reference direct(parsePolicy(name).value());
  long double seconds;
  std::uint64_t count = 0, accepted = 0;
  while (raw >> seconds) {
    Sample x;
    x.time = std::llround(seconds * kSecond);
    for (int i = 0; i < 3; ++i) raw >> x.gyro[i];
    for (int i = 0; i < 3; ++i) raw >> x.force[i];
    check(!raw.fail(), "incomplete IMU sample");
    const Frame frame{x, encode(x), ""};
    const auto out = adapter.process(frame.message);
    direct.verify(frame, out, direct.advance(frame));
    ++count;
    if (!out.odom) continue;
    ++accepted;
    Vector p;
    Rotation q;
    expected >> seconds >> p.x() >> p.y() >> p.z() >> q.x() >> q.y() >> q.z() >>
        q.w();
    check(!expected.fail() && std::llround(seconds * kSecond) == x.time,
          "native time mismatch");
    const auto& pose = out.odom->pose.pose;
    const auto& r = pose.orientation;
    check((point(pose.position) - p).norm() <= 1e-8 &&
              q.angularDistance(Rotation(r.w, r.x, r.y, r.z)) <= 1e-8,
          "native pose mismatch");
  }
  std::string extra;
  check(count && accepted && raw.eof() && !(expected >> extra),
        "incomplete native comparison");
  std::cout << "Verified " << count << " source events, " << accepted
            << " native poses at tolerance 1e-8\n";
}

}  // namespace hsio::bridge::test

int main(int argc, char** argv) {
  namespace test = hsio::bridge::test;
  using hsio::bridge::Bridge;
  using hsio::bridge::Config;
  using test::check;
  try {
    check(Config{}.policy == hsio::kDefaultPolicy.name, "wrong ROS default");
    if (argc == 3 || argc == 4) {
      test::matchNative(argv[1], argv[2],
                        argc == 4 ? std::string(argv[3]) : Config{}.policy);
      return 0;
    }
    check(argc == 1, "usage: hsio_messages [IMU NATIVE [POLICY]]");
    auto stream = test::frames();
    for (const auto& choice : hsio::kPolicyChoices) {
      Config cfg;
      cfg.policy = choice.name;
      Bridge adapter(cfg);
      test::Reference direct(choice.policy);
      for (const auto& f : stream) {
        if (f.reset) adapter.reset();
        const auto expected = direct.advance(f);
        direct.verify(f, adapter.process(f.message), expected);
      }
      auto malformed = stream.back().message;
#if HSIO_ROS == 1
      malformed.header.stamp.nsec = 1000000000U;
#else
      malformed.header.stamp.sec = -1;
#endif
      const auto bad = adapter.process(malformed);
      check(!bad.odom && bad.diagnostics.status.front().message == "bad_stamp",
            "invalid stamp accepted");
    }
    for (int k = 0; k < 3; ++k) {
      Config bad;
      if (k == 0) bad.parent = bad.child;
      if (k == 1) bad.depth = 0;
      if (k == 2) bad.policy = "unknown";
      bool rejected = false;
      try {
        const Bridge bridge(bad);
      } catch (const std::invalid_argument&) {
        rejected = true;
      }
      check(rejected, "invalid node configuration accepted");
    }
    std::cout << "All policies agree on " << stream.size() << " messages\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
