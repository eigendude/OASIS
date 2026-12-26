/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "relaxation.hpp"

namespace OASIS::TRAIN
{
// Equal chainage spacing, independent of the world coordinates of the survey.
// The first sample is at the survey origin. Do not repeat it at closure.
struct RouteResponse
{
  std::string survey; // Immutable survey version including origin and direction
  double period; // Positive nominal circuit length in metres
  std::vector<double> correction; // Signed equilibrium increment in m/s
  int64_t step; // Positive maximum integration interval in ns
  double progress; // Minimum speed along drive in m/s, negative disables guard
  double diffusion; // Additional white acceleration density on mismatch, m²/s³
};

// Split the position-dependent forcing symmetrically around the exact
// relaxation. Each kick leaves position fixed, so its tangent is a shear.
// This transports process covariance through the same local map as the
// mean, including across input boundaries. No state lives in the model.
class RouteMotion final : public OpticalMotion
{
public:
  // Configuration identifies the tape, field, step and gating parameters
  RouteMotion(std::string configuration, std::vector<VelocityInterval> tape, RouteResponse route)
    : m_route(std::move(route)), m_linear(m_route.survey + "/" + configuration, std::move(tape))
  {
    if (configuration.empty() || m_route.survey.empty() ||
        !(std::isfinite(m_route.period) && m_route.period > 0) || m_route.step <= 0 ||
        m_route.correction.empty() || !std::isfinite(m_route.progress) ||
        !(std::isfinite(m_route.diffusion) && m_route.diffusion >= 0) ||
        !std::ranges::all_of(m_route.correction, [](double v) { return std::isfinite(v); }))
      throw std::invalid_argument("Invalid route response");
  }

  std::string_view Id() const override { return "route-relaxation-v1"; }
  std::string_view Configuration() const override { return m_linear.Configuration(); }

  OpticalTransition Step(const State& state, int64_t from, int64_t to) const override
  {
    auto x = state.mean;
    if (from < 0 || to < from || !std::isfinite(x[0]) || !std::isfinite(x[1]))
      throw std::invalid_argument("Invalid route prediction");
    OpticalTransition all(0);
    const auto& inputs = m_linear.m_inputs;
    auto p = std::upper_bound(inputs.begin(), inputs.end(), from,
                              [](int64_t ns, const auto& v) { return ns < v.end; });
    auto apply = [&](const OpticalTransition& tr)
    {
      x = tr.f * x + tr.offset;
      all.f = tr.f * all.f;
      all.q = tr.f * all.q * tr.f.t() + tr.q;
    };
    while (from < to)
    {
      if (p == inputs.end() || p->begin > from)
        throw std::out_of_range("Missing route input");
      const auto end = std::min(to, p->end);
      const bool powered = p->rate && p->target;
      // Do not bootstrap motion from duty alone. A stopped or contradictory
      // posterior can recover via optical updates. Derivatives and covariance
      // are conditional on the selected mode, as for optical association.
      const double along = p->target > 0 ? x[1] : -x[1];
      if (powered && m_route.progress >= 0 && along <= m_route.progress)
      {
        apply(VelocityRelaxation::Integrate({from, end, 0, 0, p->density + m_route.diffusion},
                                            (end - from) * 1e-9));
      }
      else if (!powered)
        apply(VelocityRelaxation::Integrate(*p, (end - from) * 1e-9));
      else
      {
        while (from < end)
        {
          const auto width = std::min(m_route.step, end - from);
          const double dt = width * 1e-9;
          const double half = .5 * dt * p->rate;
          apply(Kick(x[0], half));
          apply(VelocityRelaxation::Integrate(*p, dt));
          apply(Kick(x[0], half));
          from += width;
        }
      }
      from = end;
      ++p;
    }
    all.offset = x - all.f * state.mean;
    return all;
  }

private:
  OpticalTransition Kick(double s, double half) const
  {
    const auto& field = m_route.correction;
    const double phase = s / m_route.period;
    const double index = (phase - std::floor(phase)) * field.size();
    if (!std::isfinite(index))
      throw std::domain_error("Invalid route phase");
    const size_t i = static_cast<size_t>(index) % field.size();
    const double delta = field[(i + 1) % field.size()] - field[i];
    const double derivative = delta * field.size() / m_route.period;
    OpticalTransition step(0);
    step.f(1, 0) = half * derivative;
    step.offset[1] = half * (field[i] + delta * (index - std::floor(index)) - derivative * s);
    return step;
  }
  const RouteResponse m_route;
  const VelocityRelaxation m_linear;
};
} // namespace OASIS::TRAIN
