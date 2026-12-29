// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

// Output-disabled consumer of resolved motor_replay scenarios. No I/O,
// dynamic storage, subscription, hardware access or command authority.
namespace OASIS::Prediction
{
using Time = std::int64_t;
using Digest = std::array<std::uint8_t, 32>;
enum class Source
{
  Decoded,
  NativeY
};
struct Fix
{
  Time exposure, buffer, start, done, supervisor, consumed;
  std::uint64_t generation, sensorNs, sequence;
  Digest calibration;
  Source source;
  bool direct;
  double metres, conditionalSd;
};
struct State
{
  Time epoch;
  double x, v;
};
// The upstream resolver owns polarity, Timer0 and application brackets.
// ready is absolute application + pickup + mechanical breakaway.
struct Edge
{
  Time applied, ready;
  double signedRail, traction;
};
struct Model
{
  double drive, power, dry, brake, volts, slope;
};
struct Draw
{
  State anchor;
  Model model;
  std::array<Edge, 8> edges;
  std::size_t count;
  double weight;
};
struct Result
{
  double x{}, v{}, terminal{}, variance{}, mass{}, effective{};
  std::size_t fixes{};
};

inline bool Valid(const Model& m) noexcept
{
  return m.drive > 0 && m.power > 0 && m.dry > 0 && m.brake > 0 && m.volts > 0 && m.slope >= 0 &&
         std::isfinite(m.drive + m.power + m.dry + m.brake + m.volts + m.slope);
}

inline void Advance(State& s, const Model& m, Time end, double gross, double rate) noexcept
{
  double h = static_cast<double>(end - s.epoch) * 1e-9;
  s.epoch = end;
  // Constant forcing permits at most one sign change.
  for (int part = 0; part < 2 && h > 0; ++part)
  {
    if (s.v == 0 && std::abs(gross) <= m.dry)
      return;
    const double f = gross - std::copysign(m.dry, s.v == 0 ? gross : s.v);
    const double stop =
        s.v * f < 0 ? std::log1p(-rate * s.v / f) / rate : std::numeric_limits<double>::infinity();
    const double d = std::min(h, stop), z = rate * d;
    const double p = -std::expm1(-z) / rate;
    const double psi =
        z >= .001 ? (d - p) / rate : d * d * (.5 + z * (-1. / 6 + z * (1. / 24 - z / 120)));
    s.x += s.v * p + f * psi;
    s.v = h < stop ? s.v * std::exp(-z) + f * p : 0;
    h -= d;
  }
}

inline bool Replay(const Draw& d, Time until, State& state) noexcept
{
  State s = d.anchor;
  const auto& m = d.model;
  if (s.epoch < 0 || until < s.epoch || d.count == 0 || d.count > d.edges.size() ||
      d.edges[0].applied > s.epoch || !Valid(m) || !std::isfinite(s.x) || !std::isfinite(s.v))
    return false;
  for (std::size_t i = 0; i < d.count; ++i)
  {
    const auto& u = d.edges[i];
    if (u.applied < 0 || u.ready < u.applied || !(0 <= u.traction && u.traction <= 1) ||
        !std::isfinite(u.signedRail) || (i && d.edges[i - 1].applied >= u.applied))
      return false;
    const Time end = i + 1 == d.count ? until : std::min(until, d.edges[i + 1].applied);
    if (end <= s.epoch)
      continue;
    if (s.epoch < u.ready)
      Advance(s, m, std::min(end, u.ready), 0, m.brake);
    if (s.epoch < end)
    {
      const bool live = u.signedRail != 0 && u.traction > 0;
      const double gross =
          live ? std::copysign(u.traction *
                                   std::max(0., m.drive + m.dry +
                                                    m.slope * (std::abs(u.signedRail) - m.volts)),
                               u.signedRail)
               : 0.;
      Advance(s, m, end, gross, live ? m.power : m.brake);
    }
  }
  if (!std::isfinite(s.x) || !std::isfinite(s.v))
    return false;
  state = s;
  return true;
}

// Inputs form one immutable snapshot. Require the active edge at the
// inclusive watermark. Fixes are independent, post-anchor, ordered direct
// observations from the same sensor. Roll back before a late older fix.
// Use a separate, bounded worker. A failed or late result is unavailable.
template<std::size_t N, std::size_t K>
bool Project(const std::array<Draw, N>& draws,
             const std::array<Fix, K>& fixes,
             std::size_t count,
             const Digest& calibration,
             std::uint64_t generation,
             Time through,
             Time available,
             Time decision,
             Result& result) noexcept
{
  static_assert(N > 0 && N <= 64 && K <= 8);
  if (count > K || through < 0 || through > available || available > decision ||
      calibration == Digest{})
    return false;
  for (std::size_t i = 0; i < count; ++i)
  {
    const auto& z = fixes[i];
    if (!z.direct || z.generation != generation || !z.sensorNs ||
        (z.source != Source::NativeY && z.source != Source::Decoded) ||
        z.calibration != calibration || !std::isfinite(z.metres) ||
        !std::isfinite(z.conditionalSd) || z.conditionalSd <= 0 ||
        !(through < z.exposure && z.exposure <= z.buffer && z.buffer <= z.start &&
          z.start <= z.done && z.done <= z.supervisor && z.supervisor <= z.consumed &&
          z.consumed <= decision) ||
        (i && (fixes[i - 1].exposure >= z.exposure || fixes[i - 1].sensorNs >= z.sensorNs ||
               fixes[i - 1].sequence >= z.sequence)))
      return false;
  }
  Result r{};
  double squares = 0;
  for (const auto& d : draws)
  {
    if (d.anchor.epoch != through || !std::isfinite(d.weight) || d.weight < 0 || !d.count ||
        d.count > d.edges.size())
      return false;
    const auto& last = d.edges[d.count - 1];
    if (last.signedRail != 0)
      return false;
    State s{};
    double w = d.weight;
    for (std::size_t i = 0; i < count; ++i)
    {
      const auto& z = fixes[i];
      if (!Replay(d, z.exposure, s))
        return false;
      const double delta = (z.metres - s.x) / z.conditionalSd;
      w *= std::pow(1 + .25 * delta * delta, -2.5);
    }
    if (!Replay(d, decision, s))
      return false;
    if (w == 0)
      continue;
    r.mass += w;
    squares += w * w;
    const double fraction = w / r.mass;
    r.x += fraction * (s.x - r.x);
    r.v += fraction * (s.v - r.v);
    if (!Replay(d, std::max(decision, last.applied), s))
      return false;
    const auto& m = d.model;
    const double t = std::log1p(m.brake * std::abs(s.v) / m.dry) / m.brake;
    const double rest = s.x + std::copysign((std::abs(s.v) - m.dry * t) / m.brake, s.v);
    const double shift = rest - r.terminal;
    r.terminal += fraction * shift;
    r.variance += w * shift * (rest - r.terminal);
  }
  if (!(r.mass > 0 && squares > 0))
    return false;
  r.effective = r.mass * r.mass / squares;
  r.variance /= r.mass;
  r.fixes = count;
  if (!std::isfinite(r.terminal + r.x + r.v + r.effective + r.variance))
    return false;
  result = r;
  return true;
}
} // namespace OASIS::Prediction
