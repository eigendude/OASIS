/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "optical.hpp"

#include "scene.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <stdexcept>

namespace OASIS::TRAIN
{
namespace
{
// Three seconds covers a 1.545 s host stall plus delayed tag registration.
// 384 entries allow four 30 Hz streams and 24 simultaneous arrivals.
constexpr int64_t LAG = 3000000000LL;
constexpr size_t CAP = 384;
double Square(double x)
{
  return x * x;
}
State Predict(State state, int64_t ns)
{
  const double dt = (ns - state.observedNs) * 1e-9;
  const cv::Matx22d f(1, dt, 0, 1);
  // White acceleration spectral density (m²/s³), the existing unknown
  // motion scale of 0.65 m/s² over independent 50 ms intervals
  constexpr double q = .65 * .65 * .05;
  const cv::Matx22d noise(dt * dt * dt / 3, dt * dt / 2, dt * dt / 2, dt);
  state.mean = f * state.mean;
  state.cov = f * state.cov * f.t() + noise * q;
  state.time = ns * 1e-9;
  return state;
}

double Correct(State& s, const cv::Vec2d& h, double error, double variance)
{
  const cv::Vec2d gain = s.cov * h / (h.dot(s.cov * h) + variance);
  s.mean += gain * error;
  const auto a = cv::Matx22d::eye() - gain * h.t();
  s.cov = a * s.cov * a.t() + (gain * gain.t()) * variance;
  return gain[0];
}
} // namespace

OpticalHistory::OpticalHistory(double length, std::span<const double> hallway) : m_length(length)
{
  if (hallway.empty())
    return;
  // Domain, central fit and at least one alternative. A positive
  // measurement derivative prevents a reversed track coordinate.
  if (hallway.size() < 9 || hallway.size() % 3 ||
      !std::ranges::all_of(hallway, [](double x) { return std::isfinite(x); }) ||
      hallway[0] >= hallway[1] || hallway[2] <= 0 ||
      std::max(std::abs(hallway[0]), std::abs(hallway[1])) + hallway[2] >= length / 2)
    throw std::invalid_argument("Invalid local registration interval");
  m_domain = cv::Vec3d(hallway.data());
  for (size_t i = 3; i < hallway.size(); i += 3)
  {
    if (std::abs(hallway[i + 1]) >= 1 || std::abs(hallway[i]) >= hallway[2] ||
        std::abs(hallway[i + 2]) >= LAG * 1e-9)
      throw std::invalid_argument("Invalid panel registration coefficients");
    m_fits.emplace_back(hallway.data() + i);
  }
}

OpticalHistory::Result OpticalHistory::Step(Result r, const OpticalEvent& e) const
{
  r.reason = "miss";
  r.adjustment = r.sensitivity = 0;
  r.selected = -1;
  r.flowStart = 0;
  r.residual = r.variance = 0;
  const int index = std::countr_zero(unsigned(e.source));
  const auto previous = r.last[index];
  r.last[index] = 0;
  r.occupancy = 0;
  if (e.source == 8)
  {
    r.reason = "range";
    const auto prior = r.priorRange;
    const auto elapsed = e.ns - r.depthNs;
    r.priorRange.reset();
    r.corridor = e.corridor;
    r.depthNs = e.ns;
    // A volume cannot establish identity. Continue a visually identified
    // car only with a unique, dense, connected range peak. Check continuity
    // at consecutive depth times and never initiate relocation from range.
    if (!e.corridor || e.count != 1 || e.peaks[0].support < 48 || e.peaks[0].score < .45)
      return r;
    r.priorRange = e.peaks[0].s;
    if (!r.state || !prior || elapsed > 100000000 || e.ns - r.colorNs < 100000000 ||
        e.ns - r.colorNs > 3000000000LL || e.ns - r.state->observedNs > 750000000 ||
        std::abs(Delta(*r.priorRange, *prior, m_length) - elapsed * 1e-9 * r.state->mean[1]) > .072)
      return r;
  }
  if (!e.count)
    return r;

  // Stop using a winding after one second blind. At the close Station
  // camera even a single coast must end inside the surveyed window.
  const bool live = r.state && e.ns - r.state->observedNs <= 1000000000;
  State x = live ? Predict(*r.state, e.ns) : State{};
  r.reason = "geometry";
  double best = -1e30, second = best;
  int choice = 0;
  for (int i = 0; i < e.count; ++i)
  {
    const auto& p = e.peaks[i];
    const double d = live ? Delta(p.s, x.mean[0], m_length) : 0;
    const double v = x.cov(0, 0) + Square(p.scale) + Square(p.shared) + Square(r.shared);
    if (e.source == 8 && std::abs(d) > .12)
      continue;
    // A projected stripe alone is ambiguous when a shift of half the
    // wheelbase fits within the camera mounting allowance. Require a
    // resolved wide panel and sufficient detail for a solitary bearing.
    // Seeing only one half of a side can also fit an offset part of
    // the same moving body. Require two thirds of the twelve projected
    // columns so both halves contribute, even on repeated detections.
    constexpr double panelSupport = 8. / 12.;
    if (e.source == 4 && ((p.shared > .080 && p.scale > .02) || p.support < panelSupport))
      continue;
    // Gating uses conditional motion uncertainty. A common frame error
    // cannot make the same car jump a whole body length between frames.
    if (live && e.source != 1 && e.ns - r.state->observedNs < 250000000 &&
        std::abs(d) > .040 + 3 * std::sqrt(x.cov(0, 0) + Square(p.scale)))
      continue;
    // Use only preceding range exposures within a color interval.
    // Veto clear foreground and well sampled empty corridors. Missing
    // depth has no vote. No second update from correlated RGB-D.
    double support = 0;
    if (e.source == 2 && r.corridor && !r.corridor->empty() && e.ns - r.depthNs <= 67000000)
    {
      const auto& strip = *r.corridor;
      const int n = int(strip.size());
      const int center = int(std::lround(std::fmod(p.s, m_length) / .012)) + n;
      double blocked = 1, coverage = 1;
      // Check a wider band where the view is oblique. A return in
      // any plausible slice prevents an empty-corridor veto.
      const int radius = std::clamp(int(std::ceil(p.shared / .012)), 3, 10);
      for (int k = -radius; k <= radius; k++)
      {
        const auto& a = strip[(center + k + n) % n];
        support = std::max(support, a.match);
        coverage = std::min(coverage, a.coverage);
        blocked = std::min(blocked, a.blocked);
      }
      if (blocked > .60 || (coverage > .75 && support < .03))
      {
        r.reason = "range-veto";
        continue;
      }
    }
    // Weak stripes also occur on static scenery. Require supported
    // depth or a nearby live track to use them, even after long gaps.
    if ((e.source == 2 || e.source == 4) && p.score < .72 && support < .30 &&
        (!live || std::abs(d) > .12 || e.ns - r.state->observedNs > 250000000))
    {
      r.reason = "weak";
      continue;
    }
    const double merit = .25 * support + p.score - .045 * std::min(16., Square(d) / v);
    if (merit > best)
    {
      second = best;
      best = merit;
      choice = i;
      r.occupancy = support;
    }
    else
      second = std::max(second, merit);
  }
  // One typical panel discrimination margin, never average distinct modes
  if (best - second < .09)
  {
    if (best > -1e29)
      r.reason = "ambiguous";
    return r;
  }
  Peak p = e.peaks[choice];
  cv::Vec2d h(1., 0.);
  // Select a real peak first. Model its local registration error as
  // b0 + b1 * measured chainage + b2 * velocity. This is an observation
  // equation evaluated anew on rewind. Never retime the image or use a
  // previous trajectory to manufacture a new absolute observation.
  auto registerPeak = [&](double speed)
  {
    p = e.peaks[choice];
    h[1] = r.adjustment = r.sensitivity = 0;
    if (e.source != 2 || m_fits.empty())
      return;
    const double local = Delta(p.s, 0., m_length);
    const auto [lo, hi, fade] = std::array{m_domain[0], m_domain[1], m_domain[2]};
    const double distance = std::max({0., lo - local, local - hi});
    const double w = std::max(0., 1. - distance / fade);
    // Outside the calibrated straight, account for the taper derivative
    // in the image measurement scale. Never claim increased precision.
    const double dw = distance > 0 && w > 0 ? (local < lo ? 1. : -1.) / fade : 0.;
    const auto& fit = m_fits.front();
    const cv::Vec3d terms(1., local, speed);
    const double bias = fit.dot(terms);
    if (w > 0 && std::abs(bias) < fade)
    {
      r.adjustment = w * bias;
      for (const auto& f : m_fits)
        r.sensitivity = std::max(r.sensitivity, w * std::abs((f - fit).dot(terms)));
      p.s -= r.adjustment;
      const double stretch = std::max(1., std::abs(1. - w * fit[1] - dw * bias));
      p.scale *= stretch;
      p.shared += r.sensitivity;
      h[1] = w * fit[2];
    }
  };
  registerPeak(live ? x.mean[1] : 0.);
  const double d = live ? Delta(p.s, x.mean[0], m_length) : 0;
  // Keep the shared term out of the repeated per-view likelihood.
  // Between views use relative registration spread for the association.
  const double v =
      Square(p.scale) + (live && !(x.views & e.source) ? Square(p.shared) + Square(r.shared) : 0);
  r.residual = d;
  r.variance = h.dot(x.cov * h) + v;
  const bool outside = live && (Square(d) > 16 * r.variance || std::abs(d) > .32);

  if (outside && e.source == 8)
    return r;
  if (outside)
  {
    // Require two distinct times on the same new branch within 250 ms.
    // Do not let repeated false peaks displace a continuously seen car.
    if (!r.pending || r.pending->ns >= e.ns || e.ns - r.pending->ns > 250000000 ||
        std::abs(Delta(e.peaks[choice].s, r.pending->peaks[0].s, m_length)) > .10 ||
        e.ns - r.state->observedNs < 250000000)
    {
      r.reason = "outlier";
      r.pending = e;
      r.pending->peaks[0] = e.peaks[choice];
      return r;
    }
  }
  if (!live || outside)
  {
    r.winding = !r.state;
    r.last = {};
    // A possible hand move invalidates the old velocity
    if (outside)
      registerPeak(0.);
    x.mean = {p.s, 0};
    // No optical speed yet. One chord of motion in a 250 ms gap.
    // The first measured coordinate constrains s + h[1] * v. Transform
    // the independent coordinate and speed priors back into [s, v].
    const cv::Matx22d inverse(1., -h[1], 0., 1.);
    x.cov = inverse * cv::Matx22d(Square(p.scale), 0, 0, Square(.64)) * inverse.t();
    r.shared = p.shared;
  }
  else
  {
    // Huber downweight beyond two conditional innovation scales
    const double noise = v * std::max(1., std::abs(d) / (2 * std::sqrt(r.variance)));
    const double weight = Correct(x, h, d, noise);
    // A delayed observation can have a signed gain outside [0,1].
    // Keep worst-aligned shared effects even in extrapolation.
    r.shared = std::abs(1. - weight) * r.shared + std::abs(weight) * p.shared;
    // Flow and localization share pixels. Fuse an alternative velocity
    // with covariance intersection, preserving the joint cross term.
    if (choice == 0 && e.from > 0 && e.from == previous && e.from < e.ns &&
        e.ns - e.from < 250000000 && e.speedScale > 0 && std::isfinite(e.speed) &&
        std::isfinite(e.speedScale) && std::abs(e.speed) < 4 &&
        Square(e.speed - x.mean[1]) < 9 * (x.cov(1, 1) + Square(e.speedScale)))
    {
      // Give the displacement one quarter of information, reflecting the
      // two frame endpoints and two re-used position estimates
      x.cov *= 1. / .75;
      Correct(x, {0., 1.}, e.speed - x.mean[1], 4 * Square(e.speedScale));
      r.flowStart = e.from;
    }
  }
  if (e.source != 8)
    r.colorNs = e.ns;
  else
  {
    // This range has supplied position. Do not score RGB against it again.
    r.corridor.reset();
    r.occupancy = p.score;
  }
  r.last[index] = e.ns;
  x.views = 0;
  for (int i = 0; i < 4; i++)
    if (r.last[i] && e.ns - r.last[i] <= 100000000)
      x.views |= 1 << i;
  x.time = e.ns * 1e-9;
  x.observedNs = e.ns;
  r.state = x;
  r.pending.reset();
  r.reason = e.source == 8   ? "volume"
             : e.source == 1 ? "side"
                             : (e.source == 4 && p.scale == .006 ? "end" : "stripe");
  r.selected = choice;
  return r;
}

bool OpticalHistory::Insert(const OpticalEvent& e)
{
  const Key key{e.ns, e.source};
  if (e.ns <= 0 || key <= m_cut || e.count < 0 || e.count > 2 || !std::has_single_bit(e.source) ||
      e.source > 8 || (!m_log.empty() && m_log.rbegin()->first.first - e.ns > LAG))
    return false;
  for (int i = 0; i < e.count; i++)
  {
    const auto& p = e.peaks[i];
    if (!std::isfinite(p.support) || !std::isfinite(p.s) || !std::isfinite(p.score) ||
        !(p.scale > 0 && p.scale <= .18) || !(p.shared >= 0 && p.shared <= .36) ||
        (e.source == 1 && std::abs(Delta(p.s, .128, m_length)) > .256))
      return false;
  }
  auto [it, added] = m_log.emplace(key, Entry{e, {}});
  if (!added)
    return false;
  Result previous = it == m_log.begin() ? m_base : std::prev(it)->second.result;
  for (; it != m_log.end(); ++it)
  {
    auto& row = it->second;
    previous = row.result = Step(previous, row.event);
  }
  while (m_log.size() > CAP || m_log.rbegin()->first.first - m_log.begin()->first.first > LAG)
  {
    m_base = m_log.begin()->second.result;
    m_cut = m_log.begin()->first;
    m_log.erase(m_log.begin());
  }
  return true;
}
const OpticalHistory::Result* OpticalHistory::Find(int64_t ns, uint8_t source) const
{
  auto it = m_log.find({ns, source});
  return it == m_log.end() ? nullptr : &it->second.result;
}
std::optional<State> OpticalHistory::At(int64_t ns, const char** decision) const
{
  auto reject = [&](const char* reason) -> std::optional<State>
  {
    if (decision)
      *decision = reason;
    return {};
  };
  auto next = m_log.upper_bound({ns, 255});
  if (next == m_log.begin())
    return reject("no-history");
  const auto& r = std::prev(next)->second.result;
  if (!r.state)
    return reject("uninitialized");
  if (ns - r.state->observedNs > 750000000)
    return reject("expired");
  State x = Predict(*r.state, ns);
  x.cov(0, 0) += Square(r.shared);
  if (x.cov(0, 0) > Square(.36))
    return reject("uncertain");
  if (x.views == 1 &&
      (ns - x.observedNs > 250000000 || std::abs(Delta(x.mean[0], .128, m_length)) > .256))
    return reject("station-window");
  if (decision)
    *decision = "publish";
  return x;
}
} // namespace OASIS::TRAIN
