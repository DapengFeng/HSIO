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

struct Reference {
  std::vector<TimedPose> poses;
  std::vector<size_t> segments;

  void load(const fs::path& file, Stats* stats) {
    if (!fs::exists(file)) return;
    stats->hash = io::digest(file);
    auto in = io::input(file);
    std::string line;
    bool broken = false;
    while (std::getline(in, line)) {
      TimedPose p;
      if (!io::readPose(line, &p)) {
        ++stats->invalid_gt;
        broken = true;
        continue;
      }
      if (!poses.empty() && poses.back().time >= p.time) {
        ++stats->late_gt;
        broken = true;
        continue;
      }
      if (!poses.empty() &&
          (broken || p.time - poses.back().time > io::kRefGap))
        ++stats->gt_breaks;
      broken = false;
      poses.push_back(p);
      segments.push_back(stats->gt_breaks);
    }
  }

  std::optional<size_t> at(Time t, Pose* value) const {
    const auto it =
        std::lower_bound(poses.begin(), poses.end(), t,
                         [](const TimedPose& a, Time b) { return a.time < b; });
    if (it == poses.end()) return {};
    const auto i = static_cast<size_t>(it - poses.begin());
    if (it->time == t) {
      *value = it->pose;
      return segments[i];
    }
    if (i == 0 || segments[i - 1] != segments[i]) return {};
    const auto& a = poses[i - 1];
    const double u = static_cast<double>(t - a.time) / (it->time - a.time);
    *value = interpolate(a.pose, it->pose, u);
    return segments[i];
  }
};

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

void evaluateChunk(const std::vector<Pair>& chunk,
                   const Record& record,
                   const fs::path& export_dir,
                   size_t part,
                   std::ostream* detail,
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
      metric.meters.add(errors.translation[k]);
      metric.degrees.add(errors.degrees[k]);
      *detail << record.id() << ',' << chunk[k].time << ',' << h << ','
              << errors.translation[k] << ',' << errors.degrees[k] << '\n';
    }
  }
}

Stats score(const fs::path& root,
            const fs::path& replay,
            const Record& record,
            const fs::path& out,
            std::ostream* detail) {
  Stats stats;
  const auto prefix = (replay / record.source / record.sequence).string();
  const auto prediction = readPrediction(prefix, record);
  Reference reference;
  reference.load(
      root / record.split / record.source / "gt" / (record.sequence + ".txt"),
      &stats);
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
        evaluateChunk(chunk, record, out / "pairs", part++, detail, &stats);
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

void selfTest() {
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
  args.finish();
  if (replay.empty()) throw std::runtime_error("missing --replay");
  io::outsideDataset(root, out);
  auto in = io::input(replay / "index.csv");
  auto summary = io::output(out / "summary.csv.tmp");
  auto detail = io::output(out / "windows.csv");
  detail << "source,sequence,start_ns,seconds,translation_m,rotation_deg\n";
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
    const auto stats = score(root, replay, r, out, &detail);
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
              << "\nusage: hsio_score --replay DIR --out DIR [--root DIR]\n";
    return 1;
  }
}
