// Copyright 2026 HSIO contributors
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tools/io.hpp"

namespace hsio::evaluation {
namespace {

namespace fs = std::filesystem;

struct Mean {
  double sum = 0;
  size_t n = 0;
  void add(double x) {
    if (std::isfinite(x)) {
      sum += x;
      ++n;
    }
  }
  double get() const {
    return n ? sum / n : std::numeric_limits<double>::quiet_NaN();
  }
};

constexpr std::array<int, 8> kFields{21, 22, 17, 18, 25, 26, 13, 14};
constexpr const char* kLabels = "t10,r10,t1,r1,t30,r30,ape_m,endpoint_m";

struct Metrics {
  std::array<Mean, kFields.size()> values;
  void add(const Metrics& m) {
    for (size_t i = 0; i < values.size(); ++i) values[i].add(m.values[i].get());
  }
  double t() const { return values[0].get(); }
  double r() const { return values[1].get(); }
  void write(std::ostream* out) const {
    for (const auto& x : values) *out << ',' << x.get();
  }
};

struct Comparison {
  Metrics base, candidate;
  size_t files = 0, possible = 0, count = 0;
  void add(const Comparison& x) {
    base.add(x.base);
    candidate.add(x.candidate);
    files += x.files;
    possible += x.possible;
    count += x.count;
  }
};

using Lines = std::vector<std::string>;
using Rows = std::map<std::string, Lines>;
using Groups = std::map<std::string, std::map<std::string, Comparison>>;

Rows read(const fs::path& dir) {
  auto file = io::input(dir / "summary.csv");
  std::string line;
  std::getline(file, line);
  if (line.find("possible10,n10,t10,r10") == std::string::npos)
    throw std::runtime_error("unexpected summary schema");
  Rows rows;
  while (std::getline(file, line)) {
    const auto fields = io::split(line, ',');
    if (fields.size() != 27 ||
        !rows.emplace(fields.at(2) + "/" + fields.at(3), fields).second)
      throw std::runtime_error("duplicate or incomplete row");
  }
  if (rows.empty()) throw std::runtime_error("empty score sheet");
  return rows;
}

// Never let a policy improve its score by silently dropping a difficult pair.
void checkSupport(const fs::path& a, const fs::path& b) {
  auto base = io::input(a / "windows.csv");
  auto candidate = io::input(b / "windows.csv");
  std::string left, right;
  while (std::getline(base, left)) {
    if (!std::getline(candidate, right))
      throw std::runtime_error("candidate lost windows");
    auto key = [](const std::string& s) {
      size_t i = 0;
      for (int field = 0; field < 4; ++field) {
        i = s.find(',', i);
        if (i == std::string::npos) throw std::runtime_error("bad windows");
        ++i;
      }
      return s.substr(0, i);
    };
    if (key(left) != key(right))
      throw std::runtime_error("different support: " + key(left));
  }
  if (std::getline(candidate, right))
    throw std::runtime_error("unpaired extra windows");
}

Groups combine(const Rows& a, const Rows& b) {
  if (a.size() != b.size()) throw std::runtime_error("manifest mismatch");
  Groups groups;
  for (const auto& [id, x] : a) {
    const auto& y = b.at(id);
    for (const auto i :
         {0, 4, 5, 6, 7, 8, 9, 10, 11, 12, 15, 16, 19, 20, 23, 24}) {
      if (x[i] != y[i]) throw std::runtime_error("unpaired support: " + id);
    }
    auto& g = groups[x[2]][x[4]];
    ++g.files;
    g.possible += std::stoull(x[19]);
    g.count += std::stoull(x[20]);
    for (size_t i = 0; i < kFields.size(); ++i) {
      const auto left = std::stod(x[kFields[i]]);
      const auto right = std::stod(y[kFields[i]]);
      if (std::isfinite(left) != std::isfinite(right))
        throw std::runtime_error("unpaired finite result: " + id);
      if (i < 2 && std::stoull(x[20]) && !std::isfinite(left))
        throw std::runtime_error("nonfinite 10s score: " + id);
      g.base.values[i].add(left);
      g.candidate.values[i].add(right);
    }
  }
  return groups;
}

using Changes = std::vector<std::vector<double>>;

std::pair<double, double> interval(const Changes& groups) {
  // Resample whole acquisition groups inside each source, never windows.
  std::mt19937 rng(20261231);
  std::vector<double> means;
  for (int k = 0; k < 5000; ++k) {
    Mean total;
    for (const auto& source : groups) {
      std::uniform_int_distribution<size_t> pick(0, source.size() - 1);
      Mean m;
      for (size_t j = 0; j < source.size(); ++j) m.add(source[pick(rng)]);
      total.add(m.get());
    }
    means.push_back(total.get());
  }
  return {io::quantile(means, 0.025), io::quantile(means, 0.975)};
}

void report(const Groups& groups, const fs::path& out) {
  auto detail = io::output(out / "groups.csv");
  auto sources = io::output(out / "sources.csv");
  detail << "source,group,files,n10,possible10,base_t10,candidate_t10,"
            "delta_m,base_r10,candidate_r10\n";
  sources << "source,policy,files,groups,scored_groups,n10,possible10,"
          << kLabels << '\n';
  Comparison macro;
  size_t wins = 0, group_wins = 0;
  bool safe = true;
  std::vector<double> old_scores, new_scores;
  Changes changes;
  auto write = [&](const std::string& name, const Comparison& x, size_t n) {
    for (int side : {0, 1}) {
      sources << name << ',' << (side ? "candidate" : "baseline") << ','
              << x.files << ',' << n << ',' << x.base.values[0].n << ','
              << x.count << ',' << x.possible;
      (side ? x.candidate : x.base).write(&sources);
      sources << '\n';
    }
  };
  for (const auto& [source, sessions] : groups) {
    Comparison src;
    std::vector<double> delta;
    for (const auto& [name, pair] : sessions) {
      const double x = pair.base.t(), y = pair.candidate.t();
      detail << source << ',' << name << ',' << pair.files << ',' << pair.count
             << ',' << pair.possible << ',' << x << ',' << y << ',' << y - x
             << ',' << pair.base.r() << ',' << pair.candidate.r() << '\n';
      src.add(pair);
      if (!std::isfinite(x)) continue;
      old_scores.push_back(x);
      new_scores.push_back(y);
      if (y < x) ++group_wins;
      delta.push_back(y - x);
    }
    write(source, src, sessions.size());
    macro.add(src);
    if (delta.empty()) continue;
    changes.push_back(delta);
    wins += src.candidate.t() < src.base.t();
    if (src.candidate.t() > src.base.t() * 1.05) safe = false;
    std::cout << source << " (" << delta.size() << " groups) " << src.base.t()
              << " -> " << src.candidate.t() << " m, " << src.candidate.r()
              << " deg\n";
  }
  write("macro", macro, groups.size());
  if (changes.empty()) {
    std::cout << "No eligible 10s windows; accuracy N/A\n";
    return;
  }
  const auto [low, high] = interval(changes);
  const auto old_tail = io::quantile(old_scores, 0.90);
  const auto new_tail = io::quantile(new_scores, 0.90);
  const auto& a = macro.base;
  const auto& b = macro.candidate;
  safe = safe && b.t() < a.t() && b.t() <= a.t() * 0.98 &&
         wins * 2 > changes.size() && new_tail <= old_tail * 1.05 &&
         b.r() <= a.r() * 1.05 && macro.count == macro.possible;
  std::cout << "10s coverage " << macro.count << '/' << macro.possible
            << ", source wins " << wins << '/' << changes.size()
            << ", group wins " << group_wins << '/' << old_scores.size()
            << "\nM " << a.t() << " -> " << b.t() << " m, paired change CI ["
            << low << ", " << high << "] m\nrotation " << a.r() << " -> "
            << b.r() << " deg, P90 " << old_tail << " -> " << new_tail
            << " m, worst "
            << *std::max_element(old_scores.begin(), old_scores.end()) << " -> "
            << *std::max_element(new_scores.begin(), new_scores.end())
            << " m\naccuracy gate " << (safe ? "pass" : "fail") << '\n';
}

void run(io::Args args) {
  const auto root = args.root();
  const fs::path a = args.take("baseline");
  const fs::path b = args.take("candidate");
  const fs::path out = args.take("out");
  args.finish();
  io::outsideDataset(root, out);
  const auto groups = combine(read(a), read(b));
  checkSupport(a, b);
  report(groups, out);
}

}  // namespace
}  // namespace hsio::evaluation

int main(int argc, char** argv) {
  try {
    hsio::evaluation::run(hsio::io::Args(argc, argv));
  } catch (const std::exception& e) {
    std::cerr << "compare: " << e.what()
              << "\nusage: hsio_compare --baseline DIR --candidate DIR "
                 "--out DIR [--root DIR]\n";
    return 1;
  }
}
