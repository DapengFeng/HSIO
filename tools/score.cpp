// Copyright 2026 HSIO contributors
#include <pybind11/embed.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "tools/evo.hpp"
#include "tools/io.hpp"
#include "tools/reference.hpp"

namespace hsio::evaluation {
namespace {

namespace fs = std::filesystem;
using io::TimedPose;
constexpr std::array<int, 3> kWindows{1, 10, 30};
constexpr double kMissing = std::numeric_limits<double>::quiet_NaN();

struct Sum {
  double squares = 0;
  size_t count = 0;
  void add(double x) {
    squares += x * x;
    ++count;
  }
  double rms() const { return count ? std::sqrt(squares / count) : kMissing; }
};

struct Window {
  int possible = 0;
  Sum meters;
  Sum degrees;
};

struct Stats {
  std::array<Window, 3> rpe;
  Sum ape;
  double endpoint = kMissing;
  size_t invalid_gt = 0, late_gt = 0, gt_breaks = 0;
  size_t ties = 0, conflicts = 0;
  Sum angle_difference;
  double mean_world_force = kMissing;
  size_t expected = 0, paired = 0, grid = 0;
  std::string hash = "-";
};

// Group acquisition sessions conservatively. No identifier enters the core.
std::string group(const std::string& source, const std::string& name) {
  if (source == "FordAV" || source == "KITTI") return name.substr(0, 10);
  if (source == "IDOL") return name.substr(0, name.find('_', 8));
  if (source == "Kimera") return name.substr(0, 5);
  if (source == "EuRoC" || source == "UZH_RPG_DAVIS")
    return name.substr(0, name.find('_'));
  if (source == "UZH_FPV") return name.substr(0, name.find('_'));
  if (source == "TAIL")
    return name.find("-leg-") == std::string::npos ? "wheel" : "leg";
  if (source == "Hilti-Oxford" &&
      name.find("construction") != std::string::npos)
    return "construction";
  return name.substr(0, name.find("_part_"));
}

// Evaluate the raw angular increment and gravity consistency only after
// the complete B1 trace has been sealed. Neither statistic affects scoring.
double gravityCheck(const fs::path& file, const Reference& ref) {
  auto input = io::input(file);
  std::string line;
  Time last = -kSecond;
  size_t used = 0;
  Vector sum = Vector::Zero();
  while (std::getline(input, line)) {
    Sample sample;
    Pose pose;
    if (!io::readSample(line, &sample) || sample.time - last < kSecond / 20)
      continue;
    last = sample.time;
    if (!ref.at(sample.time, &pose)) continue;
    sum += pose.orientation * sample.force;
    ++used;
  }
  return used ? sum.norm() / used : kMissing;
}

double magnitudeDifference(const Pair& a, const Pair& b) {
  const double measured =
      a.estimate.orientation.angularDistance(b.estimate.orientation);
  const double expected =
      a.reference.orientation.angularDistance(b.reference.orientation);
  return (measured - expected) * 180. / std::acos(-1.);
}

struct Record {
  std::string split, policy, source, sequence;
  std::string imu_hash, pred_hash, span_hash;
  std::string id() const { return source + "," + sequence; }
};

std::map<Time, Pose> readPrediction(const std::string& prefix,
                                    const Record& record) {
  if (io::digest(prefix + ".tum") != record.pred_hash ||
      io::digest(prefix + ".spans") != record.span_hash)
    throw std::runtime_error("modified replay output: " + record.id());
  auto in = io::input(prefix + ".tum");
  std::map<Time, Pose> result;
  std::string line;
  while (std::getline(in, line)) {
    TimedPose p;
    if (!io::readPose(line, &p) ||
        (!result.empty() && p.time <= result.rbegin()->first))
      throw std::runtime_error("invalid prediction: " + record.id());
    result.emplace(p.time, p.pose);
  }
  return result;
}

struct Components {
  double reference;
  double estimate;
  double length_error;
  double direction_error;
  double dot;
};

Vector displacement(const Pose& from, const Pose& to) {
  return from.orientation.conjugate() * (to.position - from.position);
}

Components decompose(const Pair& from, const Pair& to, double evo_error) {
  // The two displacements must each use their own initial sensor frame.
  const Vector truth = displacement(from.reference, to.reference);
  const Vector prediction = displacement(from.estimate, to.estimate);
  const double r = truth.norm();
  const double e = prediction.norm();
  // The chord length avoids cancellation near zero angular separation.
  const double direction =
      r > 0. && e > 0.
          ? std::sqrt(r) * std::sqrt(e) * (truth / r - prediction / e).norm()
          : 0.;
  const double scale =
      std::max({from.reference.position.norm(), from.estimate.position.norm(),
                to.reference.position.norm(), to.estimate.position.norm()});
  const double delta = std::abs(std::hypot(e - r, direction) - evo_error);
  if (!std::isfinite(delta) || delta > 1e-8 + 1e-12 * scale)
    throw std::runtime_error("relative displacement disagrees with evo");
  return {r, e, e - r, direction, truth.dot(prediction)};
}

struct WindowLog {
  std::ostream& metrics;
  std::ostream& components;
};

void evaluateChunk(const std::vector<Pair>& chunk,
                   const Record& record,
                   const fs::path& export_dir,
                   size_t part,
                   WindowLog log,
                   Stats* stats) {
  if (chunk.size() < 2) return;
  const auto prefix = (export_dir / record.source / record.sequence).string() +
                      "." + std::to_string(part);
  auto gt = io::output(prefix + ".ref.tum");
  auto est = io::output(prefix + ".est.tum");
  for (const auto& p : chunk) {
    io::writePose(&gt, p.time, p.reference);
    io::writePose(&est, p.time, p.estimate);
  }
  for (size_t i = 0; i < kWindows.size(); ++i) {
    const auto h = kWindows[i];
    if (chunk.size() <= static_cast<size_t>(h)) continue;
    auto& metric = stats->rpe[i];
    const auto errors = relative(chunk, h);
    for (size_t k = 0; k < errors.translation.size(); ++k) {
      if (h == 1 && record.policy == "b1")
        stats->angle_difference.add(
            magnitudeDifference(chunk[k], chunk[k + 1]));
      metric.meters.add(errors.translation[k]);
      metric.degrees.add(errors.degrees[k]);
      log.metrics << record.id() << ',' << chunk[k].time << ',' << h << ','
                  << errors.translation[k] << ',' << errors.degrees[k] << '\n';
      const auto c = decompose(chunk[k], chunk[k + h], errors.translation[k]);
      log.components << record.id() << ',' << chunk[k].time << ',' << h << ','
                     << c.reference << ',' << c.estimate << ','
                     << c.length_error << ',' << c.direction_error << ','
                     << c.dot << '\n';
    }
  }
}

Stats score(const fs::path& root,
            const fs::path& replay,
            const Record& record,
            const fs::path& out,
            WindowLog log,
            bool checked) {
  Stats stats;
  const auto prefix = (replay / record.source / record.sequence).string();
  const auto prediction = readPrediction(prefix, record);
  Reference reference;
  const auto source = root / record.split / record.source;
  const auto file = record.sequence + ".txt";
  const auto gt = source / "gt" / file;
  if (fs::exists(gt)) {
    stats.hash = io::digest(gt);
    auto in = io::input(gt);
    reference.read(&in, checked);
    stats.invalid_gt = reference.invalid;
    stats.late_gt = reference.late;
    stats.gt_breaks = reference.breaks;
    stats.ties = reference.coalesced;
    stats.conflicts = reference.conflicts;
    if (record.policy == "b1") {
      const auto imu = source / "imu" / file;
      if (io::digest(imu) != record.imu_hash)
        throw std::runtime_error("B1 audit input changed");
      stats.mean_world_force = gravityCheck(imu, reference);
    }
  }
  auto spans = io::input(prefix + ".spans");
  io::Span span{};
  size_t part = 0;
  while (spans >> span.first >> span.last) {
    // RPE must not cross input resets, missing predictions or GT holes.
    // APE gets a single alignment per input segment, not per GT fragment.
    std::vector<Pair> full, chunk;
    std::optional<size_t> prev;
    int eligible = 0;
    auto flush = [&]() {
      if (chunk.size() > 1)
        evaluateChunk(chunk, record, out / "pairs", part++, log, &stats);
      chunk.clear();
    };
    for (Time t = span.first + io::kGridStart; t <= span.last; t += kSecond) {
      ++stats.grid;
      Pose ref;
      const auto section = reference.at(t, &ref);
      if (!section || section != prev) {
        flush();
        eligible = 0;
      }
      prev = section;
      if (!section) continue;
      ++stats.expected;
      for (size_t i = 0; i < kWindows.size(); ++i)
        if (eligible >= kWindows[i]) ++stats.rpe[i].possible;
      ++eligible;
      const auto it = prediction.find(t);
      if (it == prediction.end()) {
        flush();
        continue;
      }
      ++stats.paired;
      full.push_back({t, ref, it->second});
      chunk.push_back(full.back());
    }
    flush();
    const auto ape = absolute(full);
    for (const auto x : ape) stats.ape.add(x);
    if (!ape.empty()) stats.endpoint = ape.back();
  }
  if (!spans.eof()) throw std::runtime_error("invalid interval file");
  return stats;
}

void checkDisplacements() {
  Pair from{};
  from.reference.position = Vector{7., -8., 11.};
  from.estimate.position = Vector{-4., -2., 12.};
  from.reference.orientation = increment(Vector{0., 1., -0.2});
  from.estimate.orientation = increment(Vector{0.8, 0.4, 0.});
  Pair to = from;
  to.time = kSecond;
  to.reference.position += from.reference.orientation * Vector::UnitX();
  auto test = [&](const Vector& offset, double length, double direction) {
    to.estimate.position =
        from.estimate.position + from.estimate.orientation * offset;
    const auto error = relative({from, to}, 1).translation.front();
    const auto c = decompose(from, to, error);
    if (std::abs(c.length_error - length) > 1e-10 ||
        std::abs(c.direction_error - direction) > 1e-10 ||
        std::abs(c.dot - offset.x()) > 1e-10)
      throw std::runtime_error("displacement components regression");
  };
  test(Vector::Zero(), -1., 0.);
  test({0.5, std::sqrt(0.75), 0.}, 0., 1.);
  test(-Vector::UnitX(), 0., 2.);
  test(1.5 * Vector::UnitX(), 0.5, 0.);
  to.reference = from.reference;
  const auto error = relative({from, to}, 1).translation.front();
  const auto c = decompose(from, to, error);
  if (std::abs(c.length_error - 1.5) > 1e-10 || c.direction_error != 0.)
    throw std::runtime_error("stationary reference regression");
}

void selfTest() {
  checkDisplacements();
  std::vector<Pair> pairs;
  for (int i = 0; i < 40; ++i) {
    Pose ref;
    ref.position.x() = i;
    Pose est;
    est.position.x() = 50 + 1.25 * i;
    pairs.push_back({i * kSecond, ref, est});
  }
  auto rpe = relative(pairs, 10);
  auto ape = absolute(pairs);
  if (rpe.translation.size() != 30 ||
      std::abs(rpe.translation.back() - 2.5) > 1e-10 ||
      std::abs(ape.front()) > 1e-10 || std::abs(ape.back() - 9.75) > 1e-10)
    throw std::runtime_error("evo translation regression");
  pairs[1].estimate.orientation =
      increment(Vector::UnitZ() * std::acos(-1.) / 2);
  if (std::abs(relative(pairs, 1).degrees.front() - 90.) > 1e-9)
    throw std::runtime_error("evo angle regression");
  std::cout << "evo " << evoVersion() << " APE, RPE and angles verified\n";
}

void run(io::Args args) {
  if (args.take("self-test") == "yes") {
    args.finish();
    selfTest();
    return;
  }
  const auto root = args.root();
  const fs::path replay = args.take("replay");
  const fs::path out = args.take("out");
  const auto protocol = args.take("reference", "checked");
  if (protocol != "strict" && protocol != "checked")
    throw std::runtime_error("--reference expects strict or checked");
  args.finish();
  if (replay.empty()) throw std::runtime_error("missing --replay");
  io::outsideDataset(root, out);
  auto in = io::input(replay / "index.csv");
  auto summary = io::output(out / "summary.csv.tmp");
  auto quality = io::output(out / "quality.csv");
  quality << "source,sequence,reference,merged,conflicts,n1,r1_deg,"
             "magnitude_rmse_deg,world_force_mean_norm_mps2\n";
  auto detail = io::output(out / "windows.csv");
  detail << "source,sequence,start_ns,seconds,translation_m,rotation_deg\n";
  auto components = io::output(out / "components.csv");
  components << "source,sequence,start_ns,seconds,reference_m,estimate_m,"
                "length_error_m,direction_error_m,dot_m2\n";
  summary << "split,policy,source,sequence,group,imu_sha256,gt_sha256,grid,"
             "expected,paired,invalid_gt,late_gt,gt_breaks,ape_m,endpoint_m";
  for (const int h : kWindows)
    summary << ",possible" << h << ",n" << h << ",t" << h << ",r" << h;
  summary << '\n';
  std::string line;
  std::getline(in, line);
  size_t n = 0, count = 0, expected = 0;
  while (std::getline(in, line)) {
    const auto v = io::split(line, ',');
    if (v.size() != 19 || !io::safeName(v[2]) || !io::safeName(v[3]))
      throw std::runtime_error("invalid sealed index");
    io::validateSplit(v[0]);
    const Record r{v[0], v[1], v[2], v[3], v[4], v[5], v[6]};
    const auto stats = score(root, replay, r, out, {detail, components},
                             protocol == "checked");
    quality << r.id() << ',' << protocol << ',' << stats.ties << ','
            << stats.conflicts << ',' << stats.rpe[0].degrees.count << ','
            << stats.rpe[0].degrees.rms() << ',' << stats.angle_difference.rms()
            << ',' << stats.mean_world_force << '\n';
    summary << r.split << ',' << r.policy << ',' << r.id() << ','
            << group(r.source, r.sequence) << ',' << r.imu_hash << ','
            << stats.hash << ',' << stats.grid << ',' << stats.expected << ','
            << stats.paired << ',' << stats.invalid_gt << ',' << stats.late_gt
            << ',' << stats.gt_breaks << ',' << stats.ape.rms() << ','
            << stats.endpoint;
    for (const auto& w : stats.rpe)
      summary << ',' << w.possible << ',' << w.meters.count << ','
              << w.meters.rms() << ',' << w.degrees.rms();
    summary << '\n';
    ++n;
    count += stats.rpe[1].meters.count;
    expected += stats.rpe[1].possible;
  }
  if (!n) throw std::runtime_error("empty index");
  summary.close();
  detail.close();
  components.close();
  quality.close();
  fs::rename(out / "summary.csv.tmp", out / "summary.csv");
  std::cout << "evo " << evoVersion() << ": " << n << " sequences, " << count
            << "/" << expected << " 10s windows -> " << out << '\n';
}

}  // namespace
}  // namespace hsio::evaluation

int main(int argc, char** argv) {
  // Limit native workers before CPython imports NumPy. See issue #4.
  if (::setenv("OPENBLAS_NUM_THREADS", "1", 1) != 0) return 1;
  pybind11::scoped_interpreter python(false, 0, nullptr, false);
  try {
    hsio::evaluation::run(hsio::io::Args(argc, argv));
  } catch (const std::exception& e) {
    std::cerr << "score: " << e.what()
              << "\nusage: hsio_score --replay DIR --out DIR [--root DIR] "
                 "[--reference checked|strict]\n";
    return 1;
  }
}
