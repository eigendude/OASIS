/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "tracker.hpp"

#include <cmath>
#include <stdexcept>
#include <string_view>

namespace OASIS::TRAIN
{
// Two-state white-acceleration transition over a nonnegative interval
struct OpticalTransition
{
  explicit OpticalTransition(double seconds);
  cv::Matx22d f; // Maps [m, m/s] to the next exposure
  cv::Matx22d q; // Conditional process covariance in squared state units
  cv::Vec2d offset{}; // Affine residual for a locally linearized step
  cv::Matx22d Cross(const State& state) const { return state.cov * f.t(); }
  State Advance(State state, int64_t ns) const;
};

inline OpticalTransition::OpticalTransition(double dt)
  : f(1, dt, 0, 1), q(dt * dt * dt / 3, dt * dt / 2, dt * dt / 2, dt)
{
  if (!(dt >= 0 && std::isfinite(dt)))
    throw std::invalid_argument("Invalid optical interval");

  // White acceleration density in m²/s³ from 0.65 m/s² over 50 ms
  q *= .65 * .65 * .05;
}

inline State OpticalTransition::Advance(State state, int64_t ns) const
{
  state.mean = f * state.mean + offset;
  state.cov = f * state.cov * f.t() + q;
  state.time = ns * 1e-9;
  return state;
}


// A model owns an immutable configuration, including any timestamped
// inputs. Each call must reproduce its interval without a mutable cursor.
// A nonlinear extension supplies an affine equivalent at this posterior.
class OpticalMotion
{
public:
  virtual ~OpticalMotion() = default;
  virtual std::string_view Id() const = 0;
  virtual std::string_view Configuration() const = 0;
  virtual OpticalTransition Step(const State& state, int64_t from, int64_t to) const = 0;
};

class WhiteAcceleration final : public OpticalMotion
{
public:
  std::string_view Id() const override { return "optical-cv-v1"; }
  std::string_view Configuration() const override
  {
    return "state=s_m,v_m_s;acceleration_sd_m_s2=0.65;reference_s=0.05;inputs=none";
  }
  OpticalTransition Step(const State&, int64_t from, int64_t to) const override
  {
    if (from < 0 || to < from)
      throw std::invalid_argument("Invalid motion clocks");
    return OpticalTransition((to - from) * 1e-9);
  }
};
inline const WhiteAcceleration OpticalBaseline;
} // namespace OASIS::TRAIN
