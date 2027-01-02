// Copyright 2026 HSIO contributors
#include "hsio/odometry.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {

using hsio::Event;
using hsio::kGravity;
using hsio::kSecond;
using hsio::Odometry;
using hsio::Policy;
using hsio::Rotation;
using hsio::Sample;
using hsio::Time;
using hsio::Vector;

constexpr Time kStep = kSecond / 200;

void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

Sample still(Time time) {
  return {time, Vector::Zero(), kGravity * Vector::UnitZ()};
}

void initialization() {
  for (int axis = 0; axis != 3; ++axis) {
    for (int sign : {-1, 1}) {
      Odometry odom(Policy::Strapdown);
      const Vector f = sign * kGravity * Vector::Unit(axis);
      for (int i = 0; i <= 1000; ++i) {
        odom.push({i * kStep, Vector::Zero(), f});
        check(odom.state().ready == (i >= 200), "wrong warm-up");
      }
      const auto& s = odom.state();
      check(s.pose.position.norm() < 1e-9, "gravity sign");
      check(!s.uncertain_start && s.velocity.norm() < 1e-9, "rest drift");
    }
  }
}

void motion() {
  Odometry odom(Policy::Strapdown);
  Odometry hold(Policy::Hold);
  for (int i = 0; i <= 600; ++i) {
    auto x = still(i * kStep);
    if (i > 200) x.force.x() = 2.0;
    odom.push(x);
    hold.push(x);
  }
  check(std::abs(odom.state().velocity.x() - 3.995) < 1e-10, "velocity");
  check(std::abs(odom.state().pose.position.x() - 3.9900125) < 1e-10,
        "midpoint position");
  check(hold.state().pose.position.norm() == 0.0, "hold");
  // A low-dynamic interval is not a zero-velocity measurement.
  for (int i = 601; i <= 1000; ++i) odom.push(still(i * kStep));
  check(std::abs(odom.state().velocity.x() - 4.0) < 1e-10, "coasting");
  check(odom.state().pose.position.x() > 11.9, "coasting displacement");
}

void forceReference(Policy policy) {
  for (const double g : {0., kGravity}) {
    Odometry candidate(policy);
    Odometry control(Policy::Strapdown);
    for (int i = 0; i <= 12000; ++i) {
      const Sample x{i * kStep, Vector::Zero(), g * Vector::UnitZ()};
      candidate.push(x);
      control.push(x);
    }
    const auto& state = candidate.state();
    check(state.pose.position.norm() < 1e-6, "constant force drift");
    check(state.uncertain_start == (g == 0.), "low force not reported");
    check(std::abs(state.force_reference.z() - g) < 1e-12, "wrong reference");
    if (g == 0.) {
      check(control.state().pose.position.z() < -17000, "B1 counterexample");
      check(state.correction.z() > 0.04, "missing correction");
    }
    for (int i = 1; i <= 600; ++i) {
      Sample x{(12000 + i) * kStep, Vector::Zero(), g * Vector::UnitZ()};
      if (i <= 200) x.force.x() = 2;
      candidate.push(x);
      if (i == 200) {
        check(state.velocity.x() > 1.6 && state.velocity.x() < 2.,
              "lost acceleration response");
      }
    }
    check(state.velocity.x() > 1.5, "zeroed coasting");
  }
}

void mountingAndRecovery(Policy policy) {
  const Rotation mount = hsio::increment(Vector(0.5, -0.8, 1.3));
  Odometry a(policy);
  Odometry b(policy);
  Rotation gauge = Rotation::Identity();
  for (int i = 0; i <= 1600; ++i) {
    Sample x = still(i * kStep);
    if (i > 200) {
      x.force = Vector(std::sin(i * 0.1), 2., i < 350 ? 0. : kGravity);
      x.gyro = Vector(-1., 0.4, 3.);
    }
    const auto result = a.push(x);
    b.push({x.time, mount * x.gyro, mount * x.force});
    const auto& u = a.state();
    const auto& v = b.state();
    if (result == Event::Ready) {
      gauge = v.pose.orientation * mount * u.pose.orientation.conjugate();
    }
    if (u.ready) {
      check((gauge * u.pose.position - v.pose.position).norm() < 1e-8,
            "mounting affected position");
      check((gauge * u.velocity - v.velocity).norm() < 1e-8,
            "mounting affected velocity");
    }
  }
  check(a.push(still(a.state().time + hsio::kGap + 1)) == Event::Gap,
        "force gap ignored");
  for (int i = 0; i < 600; ++i) a.push(still(a.state().time + kStep));
  check(a.state().ready && a.state().pose.position.norm() < 1e-10 &&
            a.state().correction.norm() < 1e-10,
        "pre-gap memory leaked");
}

void tiltResponse(Policy policy) {
  Odometry bias(policy), roll(policy), yaw(policy);
  const Vector rate = 0.02 * Vector::UnitX();
  for (int i = 0; i <= 12000; ++i) {
    Sample x = still(i * kStep);
    x.gyro = rate;
    bias.push(x);
    x.force = hsio::increment(-rate * (i * 0.005)) * x.force;
    roll.push(x);
    yaw.push({i * kStep, 0.02 * Vector::UnitZ(), kGravity * Vector::UnitZ()});
    const auto& s = bias.state();
    const double bound = policy == Policy::BoundedTilt ? 0.0001 : 0.0002;
    check(s.tilt_applied <= s.tilt_requested && s.tilt_applied <= bound + 1e-10,
          "exceeded tilt budget");
  }
  check(bias.state().pose.position.norm() < 100.,
        "uncontrolled transverse bias");
  check(bias.state().pose.orientation.angularDistance(Rotation::Identity()) <
            std::acos(-1.) / 180.,
        "tilt exceeded 1 deg");
  check(roll.state().pose.position.norm() <= 48.079,
        "real tilt translation regression");
  check(roll.state().pose.orientation.angularDistance(
            hsio::increment(rate * 60)) < 0.02,
        "real tilt suppressed");
  check(yaw.state().pose.position.norm() < 1e-6 &&
            yaw.state().pose.orientation.angularDistance(
                hsio::increment(1.18 * Vector::UnitZ())) < 1e-10,
        "unobservable yaw changed");
}

void acceleratingTurn(Policy policy) {
  for (int axis : {0, 1}) {
    Odometry odometry(policy);
    for (int i = 0; i <= 800; ++i) {
      const double phase = std::acos(-1.) * 0.01 * i;
      const double angle = i > 200 ? 0.1 * (1 - std::cos(phase)) : 0.;
      const double w = i > 200 ? 0.2 * std::acos(-1.) * std::sin(phase) : 0.;
      const double acceleration = i > 200 && i <= 400 ? 2. : 0.;
      const Vector force = hsio::increment(-angle * Vector::Unit(axis)) *
                           Vector(acceleration, 0., kGravity);
      odometry.push({i * kStep, w * Vector::Unit(axis), force});
      if (i == 400)
        check(odometry.state().velocity.x() > 1.6,
              "mistook linear acceleration for tilt");
    }
    const auto& v = odometry.state().velocity;
    check(v.x() > 1.5 && v.tail<2>().norm() < 0.05, "lost moving coast");
  }
}

void disturbedStart(Policy policy) {
  for (const double spike : {0., 3.}) {
    Odometry odometry(policy);
    int clipped = 0;
    for (int i = 0; i <= 24000; ++i) {
      auto x = still(i * kStep);
      x.gyro.x() = 0.05;
      if (i <= 200) x.force.x() = spike;
      odometry.push(x);
      const auto& s = odometry.state();
      check(
          s.tilt_applied <= s.tilt_requested && s.tilt_applied <= 0.0005000001,
          "recovery exceeded twice the turn");
      if (i > 22000 && s.tilt_requested > s.tilt_applied + 1e-8) ++clipped;
    }
    const auto& p = odometry.state().pose;
    const Vector up = p.orientation * Vector::UnitZ();
    check(std::atan2(up.head<2>().norm(), up.z()) < 0.04,
          "tilt did not recover");
    check(p.position.head<2>().norm() < (spike == 0. ? 280.35 : 1000.),
          "startup disturbance caused sustained drift");
    if (spike != 0.) check(clipped < 200, "still clipped after 110 seconds");
  }
}

void verticalTransient(Policy policy) {
  Odometry startup(policy), lift(policy);
  for (int i = 0; i <= 24000; ++i) {
    auto a = still(i * kStep);
    auto b = a;
    if (i <= 200) a.force.z() += 0.5;
    if (i > 200 && i <= 400) b.force.z() += 2.;
    startup.push(a);
    lift.push(b);
    const double v = lift.state().velocity.z();
    check(v > -1e-10, "reversed vertical motion");
    if (i == 400) check(v > 1.6, "lost lift response");
    if (i == 800) check(v > 1.5, "damped vertical coast");
  }
  check(startup.state().velocity.norm() < 0.25 &&
            startup.state().pose.position.norm() < 100.,
        "initial force error persisted");
}

void closedPath(Policy policy, bool stable) {
  for (double bias : {0., 0.02, 0.08}) {
    Odometry odom(policy);
    for (int i = 0; i <= 24200; ++i) {
      Sample x = still(i * kStep);
      x.gyro.x() = bias;
      if (i > 200 && i <= 12200) {
        const double phase = std::acos(-1.) * (i - 200) / 200.;
        x.force.x() = 2. * std::cos(phase);
        x.force.y() = std::cos(2. * phase);
      }
      odom.push(x);
      const auto& state = odom.state();
      if (i >= 22200 && stable)
        check(state.velocity.norm() < 0.25,
              "renewed motion in last ten seconds of rest");
      if (i == 300) {
        check(state.velocity.x() > 0.35 && state.pose.position.x() > 0.1,
              "suppressed real first excursion");
      }
      if (i == 12200 || i == 24200) {
        const double bound = bias == 0. ? 1. : (bias == 0.02 ? 55. : 600.);
        check(state.pose.position.norm() < bound,
              "unbounded drift in biased closed motion");
        if (i == 24200 && stable && bias == 0.08)
          check(state.pose.position.norm() < 87.05,
                "gravity recovery increased drift at rest");
      }
    }
  }
}

void vibratingLaunch(Policy policy) {
  for (const double amplitude : {0., 0.1, 0.3}) {
    Odometry odom(policy);
    for (int i = 0; i <= 1000; ++i) {
      Sample x = still(i * kStep);
      const double phase = std::acos(-1.) * i / 100.;
      if (i > 400 && i <= 600) x.force.x() = 2.;
      x.force.y() = amplitude * std::cos(20. * phase);
      x.force.z() += amplitude * std::cos(30. * phase);
      odom.push(x);
      if (i == 600 || i == 1000) {
        check(odom.state().velocity.x() > (i == 600 ? 1.6 : 1.5),
              "vibration suppressed launch or coast");
      }
    }
  }
}

void coastingAndBraking(Policy policy) {
  for (double amplitude : {0., 0.1, 0.3}) {
    for (double brake : {0., 2., 4.}) {
      Odometry odom(policy);
      for (int i = 0; i <= 4200; ++i) {
        Sample x = still(i * kStep);
        const double phase = std::acos(-1.) * i / 100.;
        if (i > 400 && i <= 600) x.force.x() = 2.;
        if (i > 2400 && i <= 2600) x.force.x() = -brake;
        x.force.y() = amplitude * std::cos(20. * phase);
        x.force.z() += amplitude * std::cos(30. * phase);
        odom.push(x);
        if (i == 2400 || i == 2600 || i == 4200) {
          const double expected = i == 2400 ? 2. : 2. - brake;
          check(std::abs(odom.state().velocity.x() - expected) < 0.1,
                "lost impulse on coast, brake or reversal");
        }
      }
    }
  }
  Odometry lift(policy);
  for (int i = 0; i <= 2000; ++i) {
    auto x = still(i * kStep);
    if (i > 200 && i <= 400) x.force.z() += 2.;
    lift.push(x);
  }
  check(std::abs(lift.state().velocity.z() - 2.) < 0.1, "lost vertical coast");
}

void coordinatedTurn(Policy policy) {
  const auto mount = hsio::increment(Vector(-0.45, 1.2, -0.8));
  for (double g : {0., kGravity}) {
    for (double speed : {8., -6., 0.}) {
      Odometry primary(policy), rotated(policy);
      for (int i = 0; i <= 5400; ++i) {
        const double phase = std::acos(-1.) * (i - 200) / 500.;
        const double w = i > 200 && i < 4200 ? 0.18 * std::sin(phase) : 0.;
        const Sample sample{
            i * kStep, w * Vector::UnitZ(), {0., w * speed, g}
        };
        primary.push(sample);
        rotated.push({sample.time, mount * sample.gyro, mount * sample.force});
        const auto& a = primary.state();
        const auto& b = rotated.state();
        const Vector u = a.pose.orientation.conjugate() * a.velocity;
        const Vector v = b.pose.orientation.conjugate() * b.velocity;
        check((mount * u - v).norm() < 1e-8, "turn depends on mounting");
        if (speed == 0. || i <= 200)
          check(u.norm() < 1e-8, "invented motion during rotation or rest");
        if (i == 2200 || i == 4200 || i == 5200)
          check((u - speed * Vector::UnitX()).norm() < 0.5,
                "longitudinal speed lost in a coordinated turn");
      }
      for (int i = 5401; i <= 7000; ++i) {
        Sample x = still(i * kStep);
        x.gyro.y() = 1.;
        primary.push(x);
      }
      check(
          !primary.state().turn.available && primary.state().turn.weight < 0.01,
          "kept turn despite contrary rotation");
    }
  }
}

void curveExit(Policy policy) {
  for (double g : {0., kGravity}) {
    for (double brake : {0., 2., 4.}) {
      Odometry vehicle(policy);
      for (int i = 0; i <= 104000; ++i) {
        const double phase = std::acos(-1.) * (i - 200) / 500.;
        const double w = i > 200 && i < 4200 ? 0.18 * std::sin(phase) : 0.;
        const double a = i > 4200 && i <= 5000 ? -brake : 0.;
        vehicle.push({
            i * kStep, w * Vector::UnitZ(), {a, 8. * w, g}
        });
        const auto& s = vehicle.state();
        if (i == 5200 || i == 12000 || i == 24000 || i == 104000) {
          const double expected = 8. - 4. * brake;
          check(std::abs(s.velocity.x() - expected) < 0.5,
                "lost straight speed after turn");
        }
        check(std::fpclassify(s.turn.weight) != FP_SUBNORMAL,
              "subnormal turn weight");
      }
    }
  }
}

void movingStartup(Policy policy) {
  for (double initial : {-2., 0., 2.}) {
    for (double brake : {0., 2., 4.}) {
      Odometry vehicle(policy);
      for (int i = 0; i <= 24000; ++i) {
        const double phase = std::acos(-1.) * (i - 200) / 500.;
        const double w = i > 200 && i < 4200 ? 0.18 * std::sin(phase) : 0.;
        const double a =
            i <= 200 ? initial : (i > 4200 && i <= 5000 ? -brake : 0.);
        vehicle.push({
            i * kStep, w * Vector::UnitZ(), {a, 8. * w, kGravity}
        });
        const auto& s = vehicle.state();
        if (i == 5200 || i == 12000 || i == 24000) {
          const Vector speed = s.pose.orientation.conjugate() * s.velocity;
          check(std::abs(speed.x() - (8. - 4. * brake)) < 0.5,
                "false longitudinal motion after dynamic startup");
        }
      }
      for (int i = 24001; i <= 29000; ++i) {
        vehicle.push({i * kStep, Vector::UnitY(), kGravity * Vector::UnitZ()});
      }
      check(vehicle.state().turn.weight == 0. &&
                vehicle.state().turn.body.isZero(0.),
            "did not clear abandoned turn evidence");
    }
  }
}

void missingTurn(Policy policy) {
  for (const double bias : {0., 0.02, 0.08}) {
    Odometry odometry(policy);
    for (int i = 0; i <= 24000; ++i) {
      const double angle = i < 200 ? 0. : (i < 1200 ? (i - 200) * 0.0007 : 0.7);
      const double actual = i > 200 && i <= 1200 ? 0.14 : 0.;
      const double measured = bias == 0. ? actual : (i > 1200 ? bias : 0.);
      const Vector force = hsio::increment(-angle * Vector::UnitX()) *
                           (kGravity * Vector::UnitZ());
      odometry.push({i * kStep, measured * Vector::UnitX(), force});
      if (bias != 0. && i >= 6000)
        check(odometry.state().pose.orientation.angularDistance(
                  hsio::increment(0.7 * Vector::UnitX())) < 0.05,
              "lost the recovered tilt after 30 s");
    }
    const auto& pose = odometry.state().pose;
    const double error = pose.orientation.angularDistance(
        hsio::increment(0.7 * Vector::UnitX()));
    if (bias != 0.) {
      check(error < 0.05, "constant force norm lost during tilt recovery");
      check(pose.position.norm() < (bias == 0.02 ? 100.46 : 59.79),
            "increased translation during gravity recovery");
    } else {
      check(error < 0.001 && pose.position.norm() < 1.,
            "measured rotation mistaken for lost turn");
    }
  }
}

void slowReversal(Policy policy) {
  Odometry old(Policy::CoordinatedTurn), next(policy);
  double peak = 0.;
  for (int i = 0; i <= 8200; ++i) {
    auto x = still(i * kStep);
    const double t = (i - 200) * 0.005;
    x.gyro.z() = 0.2;
    if (i > 200) {
      const double a = 0.08 * std::cos(0.2 * std::acos(-1.) * t);
      x.force +=
          hsio::increment(-0.2 * t * Vector::UnitZ()) * (a * Vector::UnitX());
    }
    old.push(x);
    next.push(x);
    peak = std::max(peak, next.state().velocity.norm());
    check((next.state().velocity - old.state().velocity).norm() < 1e-8,
          "small reversing motion lost to history magnitude");
  }
  check(peak > 0.08, "failed to move during slow reversal");
}

void vibratingTilt(Policy policy) {
  for (double yaw : {0., 0.2}) {
    for (double bias : {0., 0.08}) {
      Odometry odometry(policy);
      double squares = 0.;
      int count = 0;
      for (int i = 0; i <= 24000; ++i) {
        auto x = still(i * kStep);
        const double phase = std::acos(-1.) * i / 200.;
        x.gyro = Vector(bias, 0., yaw);
        x.force.x() += 0.30 * std::sin(30. * phase);
        x.force.z() += 0.45 * std::sin(40. * phase);
        odometry.push(x);
        if (i < 12000) continue;
        const Vector up = odometry.state().pose.orientation * Vector::UnitZ();
        const double tilt = std::atan2(up.head<2>().norm(), up.z());
        squares += tilt * tilt;
        ++count;
      }
      const auto& pose = odometry.state().pose;
      check(std::sqrt(squares / count) < 0.1,
            "excessive tilt under sustained vibration");
      if (bias == 0.) {
        const auto target = hsio::increment(119. * yaw * Vector::UnitZ());
        check(pose.orientation.angularDistance(target) < 1e-8 &&
                  pose.position.norm() < 0.03,
              "changed pure yaw or unperturbed vibration control");
      }
    }
  }
}

void synchronousYaw(Policy policy) {
  const double pi = std::acos(-1.);
  for (double amplitude : {2., -2., 0.}) {
    Odometry odometry(policy);
    for (int i = 0; i <= 16200; ++i) {
      auto x = still(i * kStep);
      if (i > 200) {
        const double phase = (i - 200) * pi / 100.;
        const double yaw = std::sin(phase) / pi;
        x.gyro.z() = 2. * std::cos(phase);
        x.force += hsio::increment(-yaw * Vector::UnitZ()) *
                   (amplitude * std::cos(phase) * Vector::UnitX());
      }
      odometry.push(x);
      const auto& state = odometry.state();
      const Vector up = state.pose.orientation * Vector::UnitZ();
      check(state.gyro_bias.norm() < 0.002,
            "oscillating yaw and translation invented gyro bias");
      check(std::atan2(up.head<2>().norm(), up.z()) < 0.01,
            "tilted during synchronous yaw");
    }
  }
}

void levelBend(Policy policy) {
  for (const double speed : {0., 12.}) {
    for (const double peak : {-0.25, 0.25}) {
      Odometry odometry(policy);
      for (int i = 0; i <= 20000; ++i) {
        auto x = still(i * kStep);
        const double t = i / 200.;
        const double w =
            peak * std::clamp(0.5 * std::min(t - 51., 71. - t), 0., 1.);
        x.gyro.z() = w;
        x.force.y() = speed * w;
        odometry.push(x);
        const auto& state = odometry.state();
        const Vector up = state.pose.orientation * Vector::UnitZ();
        check(std::atan2(up.head<2>().norm(), up.z()) < 0.01,
              "level turn invented tilt");
        if (i == 12000)
          check(std::abs(state.velocity.norm() - speed) < 0.1,
                "lost coordinated turn speed");
      }
    }
  }
}

void compoundTurn(Policy policy) {
  const auto mounting = hsio::increment(Vector(-0.8, 1.4, 0.5));
  for (double roll : {0., 0.02}) {
    for (double v : {-20., 0., 20.}) {
      Odometry vehicle(policy), rotated(policy), parallel(policy);
      for (int i = 0; i <= 26000; ++i) {
        const double u = std::acos(-1.) * (i - 200) / 800.;
        Vector w = Vector::Zero();
        if (i > 200 && i < 13000)
          w = {roll * std::sin(3 * u), 0.03 * std::sin(2 * u),
               0.04 * std::sin(u)};
        const Vector expected = v * Vector::UnitX();
        const Vector a = w.cross(expected);
        vehicle.push({i * kStep, w, a});
        rotated.push({i * kStep, mounting * w, mounting * a});
        parallel.push({i * kStep, w, v * w});
        check(parallel.state().turn.weight == 0.,
              "parallel specific force is not centripetal");
        if (v == 0.)
          check(vehicle.state().velocity.isZero(1e-9),
                "multi-axis rotation created translation");
        if (i == 3200 || i == 12800 || i == 24000) {
          const auto& s = vehicle.state();
          const auto& r = rotated.state();
          const Vector speed = s.pose.orientation.conjugate() * s.velocity;
          const Vector other = r.pose.orientation.conjugate() * r.velocity;
          check((speed - expected).norm() < 0.5, "mixed-axis turn lost speed");
          check((mounting * speed - other).norm() < 1e-8,
                "mixed-axis speed depends on mounting");
        }
      }
    }
  }
}

void contaminatedDirection(Policy policy) {
  const auto mounting = hsio::increment(Vector(0.4, -1.4, 0.75));
  const double pi = std::acos(-1.);
  for (double g : {0., kGravity}) {
    for (double initial : {-14., 14.}) {
      for (double k : {-4., 0., 4.}) {
        Odometry vehicle(policy), rotated(policy);
        for (int i = 0; i <= 26000; ++i) {
          const double u = pi * (i - 200) / 800.;
          const double w = i > 200 && i < 16200 ? 0.08 * std::sin(u) : 0.;
          const double alpha = i > 200 && i < 3400 ? k : 0.;
          const double v = initial + alpha * 0.08 * 4 * (1. - std::cos(u)) / pi;
          const Vector gyro(0., 0., w), force(alpha * w, v * w, g);
          vehicle.push({i * kStep, gyro, force});
          rotated.push({i * kStep, mounting * gyro, mounting * force});
          if (i == 12800 || i == 24000) {
            const auto& s = vehicle.state();
            const auto& r = rotated.state();
            const Vector a = s.pose.orientation.conjugate() * s.velocity;
            const Vector b = r.pose.orientation.conjugate() * r.velocity;
            check((a - initial * Vector::UnitX()).norm() < 0.5,
                  "stale axis after acceleration ended");
            check((mounting * a - b).norm() < 1e-8,
                  "axis recovery depends on mounting");
          }
        }
      }
    }
  }
}

void exitImpulse(Policy policy) {
  const auto mounting = hsio::increment(Vector(-0.7, 0.1, -0.4));
  for (double g : {0., kGravity}) {
    for (double v : {-20., 20.}) {
      for (double a : {-2., 0., 2.}) {
        Odometry vehicle(policy), rotated(policy);
        for (int i = 0; i <= 18000; ++i) {
          const double phase = std::acos(-1.) * (i - 200) / 500.;
          const double w = i > 200 && i < 4200 ? 0.2 * std::sin(phase) : 0.;
          const double along = i > 4200 && i <= 5000 ? a : 0.;
          const Vector gyro(0., 0., w), force(along, v * w, g);
          vehicle.push({i * kStep, gyro, force});
          rotated.push({i * kStep, mounting * gyro, mounting * force});
          if (i == 4000 || i == 7000 || i == 18000) {
            const auto& s = vehicle.state();
            const auto& r = rotated.state();
            const Vector expected =
                Vector::UnitX() * (i == 4000 ? v : v + 4. * a);
            const Vector u = s.pose.orientation.conjugate() * s.velocity;
            const Vector other = r.pose.orientation.conjugate() * r.velocity;
            check((u - expected).norm() < 0.5, "stale speed after turn exit");
            check((mounting * u - other).norm() < 1e-8,
                  "turn exit depends on mounting");
          }
        }
      }
    }
  }
}

void timestampRules(Policy policy) {
  constexpr Time epoch = 1700000000 * kSecond;
  Odometry a(policy);
  Odometry b(policy);
  for (int i = 0; i < 500; ++i) {
    Sample sample = still(i * kStep);
    sample.gyro.z() = 0.5;
    a.push(sample);
    sample.time += epoch;
    b.push(sample);
    sample.force.x() = 123;
    check(b.push(sample) == Event::Late, "duplicate");
    --sample.time;
    check(b.push(sample) == Event::Late, "backwards");
    sample.time += kStep;
    sample.gyro.x() = std::numeric_limits<double>::quiet_NaN();
    check(b.push(sample) == Event::Invalid, "non-finite");
    check(b.state().time - epoch == a.state().time, "rejected clock change");
    check(a.state().pose.position == b.state().pose.position, "contamination");
    check(a.state().pose.orientation.angularDistance(
              b.state().pose.orientation) < 1e-14,
          "epoch dependence");
  }
  const Rotation expected = hsio::increment(0.7475 * Vector::UnitZ());
  check(a.state().pose.orientation.angularDistance(expected) < 1e-10,
        "yaw propagation");
  check(a.push(still(a.state().time + hsio::kGap)) == Event::Updated,
        "gap boundary");
  check(a.push(still(a.state().time + hsio::kGap + 1)) == Event::Gap,
        "gap ignored");
  check(!a.state().ready && a.state().segment == 2, "segment reset");
  check(a.state().velocity.isZero() && a.state().pose.position.isZero(),
        "state reset");
}

// Each policy inherits all regression checks from its base policy.
void policyChecks(Policy policy) {
  bool stable = false;
  switch (policy) {
    case Policy::TransportSpeed:
      exitImpulse(policy);
      [[fallthrough]];
    case Policy::AdaptiveAxis:
      contaminatedDirection(policy);
      [[fallthrough]];
    case Policy::CompoundTurn:
      compoundTurn(policy);
      [[fallthrough]];
    case Policy::TurnCompensation:
      levelBend(policy);
      [[fallthrough]];
    case Policy::TransportBias:
      vibratingTilt(policy);
      synchronousYaw(policy);
      [[fallthrough]];
    case Policy::StableHistory:
      stable = true;
      missingTurn(policy);
      slowReversal(policy);
      [[fallthrough]];
    case Policy::CoordinatedTurn:
      coordinatedTurn(policy);
      curveExit(policy);
      movingStartup(policy);
      [[fallthrough]];
    case Policy::ImpulseMemory:
      coastingAndBraking(policy);
      [[fallthrough]];
    case Policy::DirectionalMemory:
      closedPath(policy, stable);
      vibratingLaunch(policy);
      [[fallthrough]];
    case Policy::VelocityHistory:
      verticalTransient(policy);
      [[fallthrough]];
    case Policy::RecoverTilt:
      disturbedStart(policy);
      [[fallthrough]];
    case Policy::BoundedTilt:
      tiltResponse(policy);
      acceleratingTurn(policy);
      [[fallthrough]];
    case Policy::ForceReference:
      forceReference(policy);
      mountingAndRecovery(policy);
      [[fallthrough]];
    case Policy::Strapdown:
      timestampRules(policy);
      break;
    case Policy::Hold:
      break;
  }
}

}  // namespace

int main() {
  try {
    initialization();
    motion();
    for (const auto& choice : hsio::kPolicyChoices) policyChecks(choice.policy);
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  std::cout << "Initialization, motion, time and reset checks passed\n";
}
