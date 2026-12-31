// Copyright 2026 HSIO contributors
#include "tools/evo.hpp"

#include <pybind11/embed.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace hsio::evaluation {
namespace {
namespace py = pybind11;
using pybind11::arg;

py::object path(const std::vector<Pair>& pairs, bool reference) {
  const auto n = static_cast<py::ssize_t>(pairs.size());
  py::array_t<double> xyz({n, py::ssize_t(3)});
  py::array_t<double> wxyz({n, py::ssize_t(4)});
  auto p = xyz.mutable_unchecked<2>();
  auto q = wxyz.mutable_unchecked<2>();
  for (py::ssize_t i = 0; i < n; ++i) {
    const Pose& s = reference ? pairs[i].reference : pairs[i].estimate;
    q(i, 0) = s.orientation.w();
    for (int j = 0; j < 3; ++j) {
      p(i, j) = s.position[j];
      q(i, j + 1) = s.orientation.vec()[j];
    }
  }
  return py::module_::import("evo.core.trajectory")
      .attr("PosePath3D")(arg("positions_xyz") = xyz,
                          arg("orientations_quat_wxyz") = wxyz);
}

std::vector<double> measure(const py::object& metric,
                            const py::tuple& paths,
                            size_t count) {
  metric.attr("process_data")(paths);
  auto errors = metric.attr("error").cast<std::vector<double>>();
  if (errors.size() != count) throw std::runtime_error("evo pair mismatch");
  if (std::any_of(errors.begin(), errors.end(),
                  [](double x) { return !std::isfinite(x); }))
    throw std::runtime_error("nonfinite evo result");
  return errors;
}

}  // namespace

std::string evoVersion() {
  return py::module_::import("evo").attr("__version__").cast<std::string>();
}

Errors relative(const std::vector<Pair>& pairs, int frames) {
  if (frames < 1 || static_cast<size_t>(frames) >= pairs.size())
    throw std::runtime_error("invalid RPE interval");
  const auto paths = py::make_tuple(path(pairs, true), path(pairs, false));
  const auto metrics = py::module_::import("evo.core.metrics");
  auto errors = [&](const char* label) {
    const auto metric = metrics.attr("RPE")(
        metrics.attr("PoseRelation").attr(label), arg("delta") = frames,
        arg("delta_unit") = metrics.attr("Unit").attr("frames"),
        arg("all_pairs") = true);
    return measure(metric, paths, pairs.size() - frames);
  };
  return {errors("translation_part"), errors("rotation_angle_deg")};
}

std::vector<double> absolute(const std::vector<Pair>& pairs) {
  if (pairs.empty()) return {};
  const auto reference = path(pairs, true);
  auto estimate = path(pairs, false);
  estimate.attr("align_origin")(reference);
  const auto metrics = py::module_::import("evo.core.metrics");
  const auto metric = metrics.attr("APE")(
      metrics.attr("PoseRelation").attr("translation_part"));
  return measure(metric, py::make_tuple(reference, estimate), pairs.size());
}

}  // namespace hsio::evaluation
