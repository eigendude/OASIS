/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "motion.hpp"

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

namespace OASIS::TRAIN
{
// One supported half-open interval of dv = rate * (target - v) dt
// plus white acceleration. Inputs and calibration belong to the caller.
struct VelocityInterval
{
  int64_t begin; // Inclusive source time in ns, nonnegative
  int64_t end; // Exclusive source time in ns, greater than begin
  double target; // Signed equilibrium velocity in m/s
  double rate; // Inverse relaxation time in 1/s, zero for free prediction
  double density; // White acceleration spectral density in m²/s³, >= 0
};

// Exact linear Gaussian transition for a right-continuous input tape.
// Configuration identifies the parameter set and immutable tape revision.
// Gaps are legal in the tape but cannot be traversed by a prediction.
class VelocityRelaxation final : public OpticalMotion
{
public:
  VelocityRelaxation(std::string configuration, std::vector<VelocityInterval> inputs)
    : m_configuration(std::move(configuration)), m_inputs(std::move(inputs))
  {
    if (m_configuration.empty() || m_inputs.empty())
      throw std::invalid_argument("Missing relaxation provenance or input");
    int64_t previous = 0;
    for (const auto& p : m_inputs)
    {
      if (p.begin < previous || p.end <= p.begin || !std::isfinite(p.target) ||
          !(std::isfinite(p.rate) && p.rate >= 0) || !(std::isfinite(p.density) && p.density >= 0))
        throw std::invalid_argument("Invalid relaxation interval");
      previous = p.end;
    }
  }

  std::string_view Id() const override { return "velocity-relaxation-v1"; }
  std::string_view Configuration() const override { return m_configuration; }

  OpticalTransition Step(const State&, int64_t from, int64_t to) const override
  {
    if (from < 0 || to < from)
      throw std::invalid_argument("Invalid motion clocks");
    OpticalTransition total(0);
    auto p = std::upper_bound(m_inputs.begin(), m_inputs.end(), from,
                              [](int64_t ns, const auto& interval) { return ns < interval.end; });
    while (from < to)
    {
      if (p == m_inputs.end() || p->begin > from)
        throw std::out_of_range("Missing velocity input");
      const int64_t end = std::min(to, p->end);
      const auto tr = Integrate(*p, (end - from) * 1e-9);
      total.offset = tr.f * total.offset + tr.offset;
      total.q = tr.f * total.q * tr.f.t() + tr.q;
      total.f = tr.f * total.f;
      from = end;
      ++p;
    }
    return total;
  }

private:
  friend class RouteMotion;
  static OpticalTransition Integrate(const VelocityInterval& p, double dt)
  {
    OpticalTransition tr(0);
    const double x = p.rate * dt;
    // Dimensionless integrals of exp(-x t) and exp(-2 x t) over [0,1]
    const double loss = -std::expm1(-x);
    const double a = x == 0 ? 1 : loss / x;
    const double b = a * (1 - loss / 2);
    // The integrated position kernel is (1 - exp(-x t)) / x.
    // Below 0.01 use the Taylor integral of its square through x^5
    // to avoid cancellation of the constant and linear terms.
    const double c =
        x < .01
            ? 1. / 3 + x * (-1. / 4 + x * (7. / 60 + x * (-1. / 24 + x * (31. / 2520 - x / 320))))
            : (1 - 2 * a + b) / (x * x);
    const double d =
        x < .01
            ? x * (.5 + x * (-1. / 6 + x * (1. / 24 + x * (-1. / 120 + x * (1. / 720 - x / 5040)))))
            : 1 - a;
    const double g = dt * a;
    tr.f = {1, g, 0, std::exp(-x)};
    tr.offset = {p.target * dt * d, p.target * loss};
    tr.q = cv::Matx22d(dt * dt * dt * c, g * g / 2, g * g / 2, dt * b) * p.density;
    return tr;
  }

  const std::string m_configuration;
  const std::vector<VelocityInterval> m_inputs;
};
} // namespace OASIS::TRAIN
