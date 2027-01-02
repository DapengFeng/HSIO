// Copyright 2026 HSIO contributors
#include "tools/io.hpp"

#include <openssl/evp.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <system_error>

namespace hsio::io {
namespace {

template <class T>
bool number(const char** cursor, const char* end, T* value) {
  while (*cursor < end && (**cursor == ' ' || **cursor == '\t')) ++*cursor;
  if (*cursor == end) return false;
  const auto result = std::from_chars(*cursor, end, *value);
  *cursor = result.ptr;
  return result.ec == std::errc() && std::isfinite(*value) &&
         (result.ptr == end || *result.ptr == ' ' || *result.ptr == '\t' ||
          *result.ptr == '\r');
}

template <size_t N>
bool parse(const std::string& line, Time* time, double (&fields)[N]) {
  const char* cursor = line.data();
  const char* end = cursor + line.size();
  long double stamp;
  if (!number(&cursor, end, &stamp) || stamp < 0 || stamp > 9.0e9L)
    return false;
  *time = std::llround(stamp * kSecond);
  for (double& field : fields) {
    if (!number(&cursor, end, &field)) return false;
  }
  while (cursor < end && (*cursor == ' ' || *cursor == '\t' || *cursor == '\r'))
    ++cursor;
  return cursor == end;
}

}  // namespace

Args::Args(int argc, char** argv) {
  for (int i = 1; i < argc; i += 2) {
    const std::string flag = argv[i];
    if (flag.rfind("--", 0) != 0 || i + 1 == argc ||
        !values.emplace(flag.substr(2), argv[i + 1]).second) {
      throw std::runtime_error("expected unique --option value: " + flag);
    }
  }
}

std::string Args::take(const std::string& name, const std::string& fallback) {
  const auto it = values.find(name);
  if (it == values.end()) return fallback;
  const auto v = it->second;
  values.erase(it);
  return v;
}

void Args::finish() const {
  if (!values.empty())
    throw std::runtime_error("unknown option --" + values.begin()->first);
}

fs::path Args::root() {
  const char* env = std::getenv("TIO_ROOT");
  const char* home = std::getenv("HOME");
  const auto fallback =
      env ? std::string(env) : std::string(home ? home : "") + "/data/TIO";
  return fs::canonical(take("root", fallback));
}

std::ifstream input(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("cannot read " + path.string());
  in.exceptions(std::ios::badbit);
  return in;
}

std::ofstream output(const fs::path& path) {
  fs::create_directories(path.parent_path());
  std::ofstream out(path);
  if (!out) throw std::runtime_error("cannot write " + path.string());
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out << std::setprecision(17);
  return out;
}

std::string digest(const fs::path& path) {
  auto in = input(path);
  std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(),
                                                              &EVP_MD_CTX_free);
  if (!ctx || EVP_DigestInit_ex(ctx.get(), EVP_sha256(), nullptr) != 1)
    throw std::runtime_error("digest initialization failed");
  std::array<char, 65536> buffer;
  while (in.read(buffer.data(), buffer.size()) || in.gcount()) {
    if (EVP_DigestUpdate(ctx.get(), buffer.data(), in.gcount()) != 1)
      throw std::runtime_error("digest update failed");
  }
  unsigned char hash[EVP_MAX_MD_SIZE];
  unsigned int length = 0;
  if (EVP_DigestFinal_ex(ctx.get(), hash, &length) != 1)
    throw std::runtime_error("digest failed");
  std::ostringstream text;
  for (unsigned int i = 0; i < length; ++i)
    text << std::hex << std::setfill('0') << std::setw(2) << int(hash[i]);
  return text.str();
}

bool readSample(const std::string& line, Sample* sample) {
  double v[6];
  if (!parse(line, &sample->time, v)) return false;
  sample->gyro = Vector(v[0], v[1], v[2]);
  sample->force = Vector(v[3], v[4], v[5]);
  return sample->gyro.norm() <= 1e3 && sample->force.norm() <= 1e4;
}

bool readPose(const std::string& line, TimedPose* pose) {
  double v[7];
  if (!parse(line, &pose->time, v)) return false;
  pose->pose.position = Vector(v[0], v[1], v[2]);
  Rotation q(v[6], v[3], v[4], v[5]);
  if (std::abs(q.norm() - 1.0) > 1e-2) return false;
  pose->pose.orientation = q.normalized();
  return true;
}

void writePose(std::ostream* out, Time time, const Pose& pose) {
  const auto& p = pose.position;
  const auto& q = pose.orientation;
  *out << time / kSecond << '.' << std::setfill('0') << std::setw(9)
       << time % kSecond << ' ' << p.x() << ' ' << p.y() << ' ' << p.z() << ' '
       << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
}

bool safeName(const std::string& name) {
  return !name.empty() && name != "." && name != ".." &&
         name.find_first_of(",/\\\t\n\r") == std::string::npos;
}

void validateSplit(const std::string& name) {
  if (name != "train" && name != "eval" && name != "test")
    throw std::runtime_error("expected train, eval or test");
}

void outsideDataset(const fs::path& root, const fs::path& destination) {
  if (destination.empty()) throw std::runtime_error("missing output path");
  const auto target = fs::weakly_canonical(fs::absolute(destination));
  const auto rel = target.lexically_relative(fs::canonical(root));
  if (rel.empty() || *rel.begin() != "..")
    throw std::runtime_error("output must be outside the read-only TIO root");
  if (fs::exists(target) && !fs::is_empty(target))
    throw std::runtime_error("refusing to overwrite " + target.string());
}

std::vector<std::string> split(const std::string& line, char separator) {
  std::vector<std::string> result;
  std::istringstream stream(line);
  std::string s;
  while (std::getline(stream, s, separator)) result.push_back(s);
  return result;
}

double quantile(std::vector<double> sorted, double fraction) {
  if (sorted.empty()) return std::numeric_limits<double>::quiet_NaN();
  const size_t k = static_cast<size_t>(fraction * (sorted.size() - 1));
  std::nth_element(sorted.begin(), sorted.begin() + k, sorted.end());
  return sorted[k];
}

}  // namespace hsio::io
