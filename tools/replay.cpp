// Copyright 2026 HSIO contributors
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "tools/io.hpp"

namespace hsio::io {
namespace {
struct Job {
  std::string source;
  std::string name;
  fs::path path;
};

std::vector<Job> discover(const fs::path& root,
                          const std::string& source,
                          const std::string& sequence) {
  std::vector<Job> jobs;
  for (const auto& dir : fs::directory_iterator(root)) {
    const std::string dataset = dir.path().filename();
    const auto folder = dir.path() / "imu";
    if (!source.empty() && dataset != source) continue;
    if (!fs::is_directory(folder)) continue;
    for (const auto& file : fs::directory_iterator(folder)) {
      const std::string name = file.path().stem();
      if (!file.is_regular_file() || file.path().extension() != ".txt")
        continue;
      if (!sequence.empty() && name != sequence) continue;
      if (!safeName(name) || !safeName(dataset))
        throw std::runtime_error("invalid sequence identifier");
      jobs.push_back({dataset, name, file.path()});
    }
  }
  if (jobs.empty()) throw std::runtime_error("no matching IMU files");
  std::sort(jobs.begin(), jobs.end(),
            [](const Job& a, const Job& b) { return a.path < b.path; });
  return jobs;
}

using Clock = std::chrono::steady_clock;
using Nanoseconds = std::chrono::nanoseconds;
struct Result {
  std::string row;
  std::exception_ptr error;
};

std::string replay(
    const Job& job, const fs::path& out, Policy policy, bool full, bool trace) {
  const auto start = Clock::now();
  const auto prefix = (out / job.source / job.name).string();
  auto in = input(job.path);
  auto grid = output(prefix + ".tum");
  auto events = output(prefix + ".events.csv");
  auto intervals = output(prefix + ".spans");
  events << "row,time_ns,segment,event,uncertain_start\n";
  std::optional<std::ofstream> native;
  if (full) native.emplace(output(prefix + ".native.tum"));
  std::optional<std::ofstream> diagnostics;
  if (trace) {
    diagnostics.emplace(output(prefix + ".trace.csv"));
    *diagnostics
        << "row,time_ns,segment,vx,vy,vz,ref_x,ref_y,ref_z,"
           "dv_x,dv_y,dv_z,uncertain_start,"
           "tilt_requested_rad,tilt_applied_rad,"
           "unfiltered_vx,unfiltered_vy,unfiltered_vz,velocity_gain,"
           "cross_variance,short_weight,impulse_active,"
           "turn_weight,turn_coherence,turn_vx,turn_vy,turn_vz,turn_reason,"
           "tilt_recovery,history_excess_mps,history_limited,"
           "gyro_bias_x,gyro_bias_y,gyro_bias_z,"
           "centripetal_x,centripetal_y,centripetal_z,turn_full_rank,turn_axis_"
           "step,turn_speed_correction\n";
  }

  std::vector<Span> spans;
  std::vector<double> costs;
  size_t rows = 0, invalid = 0, late = 0, ticks = 0, warm = 0;
  size_t uncertain = 0;
  Odometry estimator(policy);
  bool turning = false;
  bool carrying = false;
  std::optional<TimedPose> last;
  std::string line;
  Time tick = 0;
  while (std::getline(in, line)) {
    ++rows;
    Sample sample;
    if (!readSample(line, &sample)) {
      ++invalid;
      events << rows << ",,," << "invalid,0\n";
      continue;
    }
    // Determine evaluation support from valid input alone.
    if (!spans.empty() && sample.time <= spans.back().last) {
      ++late;
    } else if (spans.empty() || sample.time - spans.back().last > kGap) {
      spans.push_back({sample.time, sample.time});
      tick = sample.time + kGridStart;
      last.reset();
    } else {
      spans.back().last = sample.time;
    }
    const auto before = Clock::now();
    const Event event = estimator.push(sample);
    costs.push_back(
        std::chrono::duration_cast<Nanoseconds>(Clock::now() - before).count());
    const auto& s = estimator.state();
    if (event == Event::Invalid)
      throw std::runtime_error("input validity contract mismatch");
    if (event != Event::Updated && event != Event::Warming) {
      const char* label = event == Event::Gap    ? "gap"
                          : event == Event::Late ? "late"
                                                 : "ready";
      events << rows << ',' << sample.time << ',' << s.segment << ',' << label
             << ',' << s.uncertain_start << '\n';
    }
    if (event == Event::Late) continue;
    if (event == Event::Gap) turning = carrying = false;
    if (turning != s.turn.available || carrying != s.turn.carrying) {
      turning = s.turn.available;
      carrying = s.turn.carrying;
      events << rows << ',' << sample.time << ',' << s.segment << ','
             << s.turn.reason << ',' << s.uncertain_start << '\n';
    }
    if (event == Event::Updated && *s.impulse_event)
      events << rows << ',' << sample.time << ',' << s.segment << ','
             << s.impulse_event << ',' << s.uncertain_start << '\n';
    if (event == Event::Ready && s.uncertain_start) ++uncertain;
    if (!s.ready) {
      ++warm;
      continue;
    }
    if (!s.pose.position.allFinite() || !s.velocity.allFinite() ||
        !s.pose.orientation.coeffs().allFinite() ||
        std::abs(s.pose.orientation.norm() - 1.) > 1e-9)
      throw std::runtime_error("non-finite or non-unit odometry");
    if (native) writePose(&*native, s.time, s.pose);
    if (diagnostics) {
      *diagnostics << rows << ',' << s.time << ',' << s.segment;
      for (const auto* vector :
           {&s.velocity, &s.force_reference, &s.correction})
        for (int j = 0; j < 3; ++j) *diagnostics << ',' << (*vector)[j];
      *diagnostics << ',' << s.uncertain_start << ',' << s.tilt_requested << ','
                   << s.tilt_applied;
      for (int j = 0; j < 3; ++j) *diagnostics << ',' << s.unconstrained[j];
      *diagnostics << ',' << s.velocity_gain << ',' << s.cross_variance << ','
                   << s.short_weight << ',' << s.impulse_active << ','
                   << s.turn.weight << ',' << s.turn.coherence;
      for (int j = 0; j < 3; ++j) *diagnostics << ',' << s.turn.body[j];
      *diagnostics << ',' << s.turn.reason << ',' << s.tilt_recovery << ','
                   << s.history_excess << ',' << s.history_limited;
      for (int j = 0; j < 3; ++j) *diagnostics << ',' << s.gyro_bias[j];
      for (int j = 0; j < 3; ++j) *diagnostics << ',' << s.centripetal[j];
      *diagnostics << ',' << s.turn.full_rank;
      *diagnostics << ',' << s.turn.axis_step;
      *diagnostics << ',' << s.turn.speed_correction;
      *diagnostics << '\n';
    }
    // Only the evaluator's display grid is interpolated. The state above is
    // strictly causal and never receives this value.
    while (tick <= s.time) {
      if (last && last->time <= tick && s.time - last->time <= kGap) {
        const double t =
            static_cast<double>(tick - last->time) / (s.time - last->time);
        writePose(&grid, tick, interpolate(last->pose, s.pose, t));
        ++ticks;
      }
      tick += kSecond;
    }
    last = TimedPose{s.time, s.pose};
  }
  double duration = 0;
  for (const auto& span : spans) {
    intervals << span.first << ' ' << span.last << '\n';
    duration += static_cast<double>(span.last - span.first) / kSecond;
  }
  intervals.close();
  grid.close();
  events.close();
  if (native) native->close();
  if (diagnostics) diagnostics->close();
  std::ostringstream row;
  row << job.source << ',' << job.name << ',' << digest(job.path) << ','
      << digest(prefix + ".tum") << ',' << digest(prefix + ".spans") << ','
      << rows << ',' << invalid << ',' << late << ',' << spans.size() << ','
      << warm << ',' << uncertain << ',' << ticks << ',' << duration << ','
      << quantile(costs, 0.50) << ',' << quantile(costs, 0.95) << ','
      << quantile(costs, 0.99) << ','
      << std::chrono::duration<double>(Clock::now() - start).count();
  return row.str();
}

void run(Args args) {
  const auto root = args.root();
  const auto splitName = args.take("split", "train");
  validateSplit(splitName);
  const fs::path out = args.take("out");
  outsideDataset(root, out);
  const auto source = args.take("source");
  const auto name = args.take("sequence");
  const auto mode = args.take("policy", kDefaultPolicy.name);
  const auto native = args.take("native", "no");
  const auto trace = args.take("trace", "no");
  const int threads = std::stoi(args.take("jobs", "4"));
  args.finish();
  if (threads < 1 || threads > 64) throw std::runtime_error("invalid jobs");
  if (native != "yes" && native != "no")
    throw std::runtime_error("expected --native yes or no");
  if (trace != "yes" && trace != "no")
    throw std::runtime_error("expected --trace yes or no");
  const auto policy = parsePolicy(mode);
  if (!policy) throw std::runtime_error("unknown policy: " + mode);
  const auto jobs = discover(root / splitName, source, name);
  std::vector<Result> results(jobs.size());
  std::atomic<size_t> next{0};
  std::vector<std::thread> workers;
  for (int i = 0; i < threads; ++i) {
    workers.emplace_back([&]() {
      for (;;) {
        const size_t idx = next.fetch_add(1);
        if (idx >= jobs.size()) break;
        try {
          results[idx].row =
              replay(jobs[idx], out, *policy, native == "yes", trace == "yes");
        } catch (...) {
          results[idx].error = std::current_exception();
        }
      }
    });
  }
  for (auto& worker : workers) worker.join();
  auto index = output(out / "index.csv.tmp");
  index << "split,policy,source,sequence,imu_sha256,prediction_sha256,"
           "spans_sha256,rows,invalid,late,segments,warmup,uncertain,points,"
           "seconds,p50_ns,p95_ns,p99_ns,wall_s\n";
  for (const auto& result : results) {
    if (result.error) std::rethrow_exception(result.error);
    index << splitName << ',' << mode << ',' << result.row << '\n';
  }
  index.close();
  fs::rename(out / "index.csv.tmp", out / "index.csv");
  std::cout << mode << ": sealed " << jobs.size() << " sequences in " << out
            << '\n';
}
}  // namespace
}  // namespace hsio::io

int main(int argc, char** argv) {
  try {
    hsio::io::run(hsio::io::Args(argc, argv));
  } catch (const std::exception& e) {
    std::cerr << "replay: " << e.what() << '\n'
              << "usage: hsio_replay --out DIR [--policy ";
    const char* separator = "";
    for (const auto& choice : hsio::kPolicyChoices) {
      std::cerr << separator << choice.name;
      separator = "|";
    }
    std::cerr << "] [--jobs N] [--root DIR] [--split train] [--source NAME] "
                 "[--sequence STEM] [--native yes|no] [--trace yes|no]\n"
              << "default policy: " << hsio::kDefaultPolicy.name << '\n';
    return 1;
  }
}
