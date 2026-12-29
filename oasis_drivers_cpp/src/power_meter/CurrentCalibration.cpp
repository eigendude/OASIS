/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "CurrentCalibration.hpp"

#include <algorithm>
#include <cmath>

namespace OASIS::PowerMeter
{
namespace
{
bool Digest(const std::string& s)
{
  return s.size() == 64 && s.find_first_not_of("0123456789abcdef") == std::string::npos;
}
bool Inside(double x, std::array<double, 2> bounds)
{
  return std::isfinite(bounds[0]) && std::isfinite(bounds[1]) && bounds[0] < bounds[1] &&
         bounds[0] <= x && x <= bounds[1];
}
template<std::size_t N>
bool Valid(std::array<std::array<double, N>, N> a)
{
  for (std::size_t i = 0; i < N; ++i)
    for (std::size_t j = 0; j < N; ++j)
      if (!std::isfinite(a[i][j]) || a[i][j] != a[j][i])
        return false;
  // Symmetric elimination including zero-variance components
  for (std::size_t i = 0; i < N; ++i)
  {
    if (a[i][i] < 0 || !std::isfinite(a[i][i]))
      return false;
    for (std::size_t j = i + 1; j < N; ++j)
    {
      if (a[i][i] == 0)
      {
        if (a[i][j] != 0)
          return false;
        continue;
      }
      for (std::size_t k = i + 1; k < N; ++k)
        a[j][k] -= a[i][j] / a[i][i] * a[i][k];
    }
  }
  return true;
}
template<std::size_t N>
double Variance(const std::array<double, N>& j, const std::array<std::array<double, N>, N>& c)
{
  double v = 0;
  for (std::size_t i = 0; i < N; ++i)
    for (std::size_t k = 0; k < N; ++k)
      v += j[i] * c[i][k] * j[k];
  return v;
}
} // namespace

CorrectedCurrent CorrectCurrent(const CurrentCalibration& f, const CurrentObservation& x)
{
  using S = CalibrationStatus;
  if (!x.sample)
    return {S::Missing};
  if (!x.sample->current_valid || std::abs(SignExtend(x.sample->word >> 16, 16)) > 0.84 * 32768)
    return {S::Saturated};
  const auto [b, g, t, v] = f.coefficients;
  if (f.schema != 1 || f.revision.empty() || f.sensor.empty() || !Digest(f.source) ||
      !Digest(f.configuration) || !Digest(f.holdout) || f.holdout == f.source || f.start_ns <= 0 ||
      f.start_ns >= f.end_ns || (f.polarity != 1 && f.polarity != -1) || !(g > 0) ||
      !std::isfinite(g) || !std::isfinite(b) || !std::isfinite(t) || !std::isfinite(v) ||
      !std::isfinite(x.sample->amperes) || !Inside(f.reference_k, f.temperature) ||
      !Inside(f.reference_v, f.supply) || !Valid(f.covariance) || !Valid(x.covariance))
    return {};
  if (f.sensor != x.sensor || f.configuration != x.configuration || x.utc_ns < f.start_ns ||
      x.utc_ns >= f.end_ns)
    return {S::Stale};
  if (!Inside(x.temperature_k, f.temperature) || !Inside(x.supply_v, f.supply))
    return {S::Outside};
  const double dt = x.temperature_k - f.reference_k, dv = x.supply_v - f.reference_v;
  const double a = f.polarity / g;
  const double i = a * (x.sample->amperes - b - t * dt - v * dv);
  if (!Inside(i, f.current))
    return {S::Outside};
  const Gradient j{-a, -i / g, -a * dt, -a * dv};
  const std::array<double, 3> w{a, -a * t, -a * v};
  const double shared = Variance(j, f.covariance), measurement = Variance(w, x.covariance);
  if (!std::isfinite(shared + measurement) || shared < 0 || measurement < 0)
    return {};
  return {S::Valid, i, shared, measurement, j};
}

std::optional<double> SampleRms(std::span<const CorrectedCurrent> values)
{
  if (values.empty())
    return std::nullopt;
  double sum = 0;
  for (const auto& x : values)
  {
    if (x.status != CalibrationStatus::Valid)
      return std::nullopt;
    sum += x.amperes * x.amperes;
  }
  if (!std::isfinite(sum))
    return std::nullopt;
  return std::sqrt(sum / values.size());
}
} // namespace OASIS::PowerMeter
