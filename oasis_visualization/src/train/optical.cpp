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
#include <utility>

namespace OASIS::TRAIN
{
namespace
{
// Three seconds covers a 1.545 s host stall plus delayed tag registration.
// 474 entries allow five 30 Hz streams and 24 simultaneous arrivals.
constexpr int64_t LAG = 3000000000LL;
constexpr size_t CAP = 474;
// Same 100 ms evidence window as the optical status and view mask
constexpr int64_t RECENT = 100000000;
double Square(double x)
{
  return x * x;
}
double Correct(State& s,
               const cv::Vec2d& h,
               double error,
               double variance,
               double priorShared = 0.,
               double measuredShared = 0.)
{
  const auto ph = s.cov * h;
  // Across views, weight both coordinates with their registration
  // variances. Using only the incoming allowance favors the first camera.
  // Keep these terms out of the repeatable position noise. The caller
  // retains their worst-aligned envelope through the actual position gain.
  const double relative = Square(priorShared) + Square(measuredShared);
  const cv::Vec2d gain =
      (ph + cv::Vec2d(Square(priorShared), 0.)) / (h.dot(ph) + variance + relative);
  s.mean += gain * error;
  const auto a = cv::Matx22d::eye() - gain * h.t();
  s.cov = a * s.cov * a.t() + (gain * gain.t()) * variance;
  // Velocity still carries uncertainty from inter-camera offsets.
  s.cov(1, 1) += Square(gain[1]) * relative;
  return gain[0];
}
} // namespace

OpticalHistory::OpticalHistory(double length,
                               std::span<const double> hallway,
                               std::shared_ptr<const OpticalMotion> motion,
                               bool independentDepth,
                               bool partialPanels)
  : m_length(length),
    m_independentDepth(independentDepth),
    m_partialPanels(partialPanels),
    m_motion(std::move(motion))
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
  r.measurementVariance = 0;
  r.robustWeight = 1.;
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
    if (m_independentDepth)
    {
      // A new, box-sized shell is evidence even when its background
      // was a hole. Require three distinct exposures for acquisition.
      r.reason = "insufficient-change";
      if (!e.count || e.peaks[0].support < 8 || e.peaks[0].score < .065)
      {
        r.rangeCount = 0;
        return r;
      }
      const auto& p = e.peaks[0];
      bool coherent = prior && elapsed > 0 && elapsed <= 120000000 &&
                      std::abs(Delta(p.s, *prior, m_length)) < .055 + 1.3 * elapsed * 1e-9;
      r.priorRange = p.s;
      r.rangeCount = coherent ? std::min(3, r.rangeCount + 1) : 1;
      bool recent = r.state && e.ns - r.state->observedNs < 250000000;
      if (!recent && (r.rangeCount < 3 || p.score < .105))
      {
        r.reason = "tentative-range";
        return r;
      }
      if (!recent && e.count == 2 && p.score - e.peaks[1].score < .09)
      {
        r.rangeCount = 0;
        r.reason = "ambiguous";
        return r;
      }
    }
    else
    {
      // A volume cannot establish identity. Continue a visually identified
      // car only with a unique, dense, connected range peak. Check continuity
      // at consecutive depth times and never initiate relocation from range.
      if (!e.corridor || e.count != 1 || e.peaks[0].support < 48 || e.peaks[0].score < .45)
        return r;
      r.priorRange = e.peaks[0].s;
      if (!r.state || !prior || elapsed > 100000000 || e.ns - r.colorNs < 100000000 ||
          e.ns - r.colorNs > 3000000000LL || e.ns - r.state->observedNs > 750000000 ||
          std::abs(Delta(*r.priorRange, *prior, m_length) - elapsed * 1e-9 * r.state->mean[1]) >
              .072)
        return r;
    }
  }
  if (!e.count)
    return r;

  // Stop using a winding after one second blind.
  const bool live = r.state && e.ns - r.state->observedNs <= 1000000000;
  const bool panel = e.source == 2 || e.source == 4 || e.source == 16;
  // With no anchor, discarding the strongest occluded stripe can promote
  // a weaker projection on the far bend. At exactly eight of twelve probes
  // the hidden extent remains ambiguous when another route also fits.
  if (!live && panel && e.count == 2)
  {
    const auto& top = e.peaks[e.peaks[1].score > e.peaks[0].score ? 1 : 0];
    if (top.support < FULL_PANEL || (top.support == FULL_PANEL && top.shared > 0.))
    {
      r.reason = "ambiguous";
      return r;
    }
  }
  State x =
      live ? Motion().Step(*r.state, r.state->observedNs, e.ns).Advance(*r.state, e.ns) : State{};
  r.reason = "geometry";
  double best = -1e30, second = best;
  int choice = 0;
  for (int i = 0; i < e.count; ++i)
  {
    const auto& p = e.peaks[i];
    const double d = live ? Delta(p.s, x.mean[0], m_length) : 0;
    const double v = x.cov(0, 0) + Square(p.scale) + Square(p.shared) + Square(r.shared);
    if (m_independentDepth && e.source == 8 && (p.support < 8 || p.score < .065))
      continue;
    if (e.source == 8 && std::abs(d) > .12)
      continue;
    // The same projected panel test applies to every color camera.
    // A half-visible side can track the wrong end of the moving body.
    if (panel && p.support < FULL_PANEL)
    {
      // Partial panels can briefly extend a full observation. Fragments
      // cannot renew their own anchor or establish a new branch.
      if (!m_partialPanels || !live || !r.anchorNs || e.ns - r.anchorNs > 500000000 ||
          e.ns - r.state->observedNs > 300000000 || p.support < 5. / 12. || p.score < .64 ||
          std::abs(d) > .064)
        continue;
    }
    // A common mounting error cannot make a car jump a body length.
    // Test conditional motion before ranking rivals, including close views.
    if (live && e.ns - r.state->observedNs < 250000000)
    {
      const double conditional = x.cov(0, 0) + Square(p.scale);
      if (e.source != 8 && std::abs(d) > .080 && Square(d) > 6.25 * conditional)
      {
        r.reason = "panel-jump";
        continue;
      }
      if (std::abs(d) > .040 + 3 * std::sqrt(conditional))
        continue;
    }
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
      // A precise camera fix does not resolve the longitudinal extent
      // of a stripe. Test the negative evidence over its conditional
      // three-sigma interval plus the shared registration allowance.
      // Keep the original search cap. A distant slice can invalidate
      // a veto but must not corroborate a weak or ambiguous identity.
      const int radius = std::clamp(int(std::ceil(p.shared / .012)), 3, 10);
      const int extent = std::clamp(int(std::ceil((p.shared + 3 * p.scale) / .012)), radius, 10);
      double possible = 0;
      for (int k = -extent; k <= extent; k++)
      {
        const auto& a = strip[(center + k + n) % n];
        possible = std::max(possible, a.match);
        if (std::abs(k) <= radius)
          support = std::max(support, a.match);
        coverage = std::min(coverage, a.coverage);
        blocked = std::min(blocked, a.blocked);
      }
      if (blocked > .60 || (coverage > .75 && possible < .03))
      {
        r.reason = "range-veto";
        continue;
      }
    }
    // Weak stripes also occur on static scenery. Require supported
    // depth or a nearby live track to use them, even after long gaps.
    if (panel && p.score < .72 && support < .30 &&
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
  const bool fragment = m_partialPanels && panel && p.support < FULL_PANEL;
  const double d = live ? Delta(p.s, x.mean[0], m_length) : 0;
  // A fragment can sample a different part of the body on every
  // exposure. Include relative alignment even on consecutive hits.
  const bool crossView = live && (fragment || !(x.views & e.source));
  const double v = Square(p.scale) + (crossView ? Square(p.shared) + Square(r.shared) : 0.);
  r.residual = d;
  r.variance = h.dot(x.cov * h) + v;
  const bool outside = live && (Square(d) > 16 * r.variance || std::abs(d) > .32);

  if (outside && (e.source == 8 || fragment))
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
    r.segmentNs = e.ns;
    r.winding = !r.state;
    r.last = {};
    r.matches = {};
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
    const double inflation = std::max(1., std::abs(d) / (2 * std::sqrt(r.variance)));
    r.robustWeight = 1. / inflation;
    const double noise = Square(p.scale) + v * (inflation - 1.);
    // A coarse view can have slightly smaller total uncertainty than
    // a repeated fine fix. Switching references at that near tie spends
    // the common alignment error on every re-entry, even in a parked
    // scene. Require an advantage exceeding one incoming detail variance
    // to switch. Conversely, finer pixels cannot justify moving the
    // reference to a view whose registration makes its total variance
    // worse by more than either detail variance. In both cases update
    // with relative registration noise and retain the shared envelope.
    const double detail = Square(p.scale);
    const double marginal = detail + Square(p.shared);

    // Depth and color have different registration errors. For positive
    // position gain k, the worst-aligned shared term is S + k(D-S).
    // The derivative of the total variance at zero is 2(S(D-S)-Pss).
    // When nonnegative, no positive gain improves that bound. While
    // motion is unresolved and the innovation lies inside the depth
    // allowance, keep a repeated full color reference. This decision
    // neither supplies a fresh observation nor constrains speed to zero.
    if (e.source == 8 && m_independentDepth && Square(x.mean[1]) <= x.cov(1, 1) &&
        std::abs(d) <= p.shared && r.shared * (p.shared - r.shared) >= x.cov(0, 0))
    {
      for (size_t i = 0; i < r.last.size(); ++i)
      {
        const auto& match = r.matches[i];
        // Same 250 ms interval used for recent identity at range acquisition
        if (r.last[i] && e.ns - r.last[i] <= 250000000 && match.repeated &&
            match.marginal + std::max(match.detail, detail) < marginal)
        {
          r.reason = "range-registration";
          return r;
        }
      }
    }

    // A fragment can correct predicted motion, but it cannot spend
    // the reference's alignment uncertainty on a change of origin.
    bool relative = fragment;
    for (size_t i = 0; i < r.last.size(); ++i)
    {
      const auto& match = r.matches[i];
      // Prefer a fresh full color fix with finer detail and lower
      // total variance over a fragment with unknown alignment.
      // Even before the second full fix, do not turn the unknown
      // offset into velocity or extend freshness on that basis.
      if (fragment && (1U << i) != 8 && r.last[i] && e.ns - r.last[i] <= RECENT &&
          match.detail > 0 && match.detail < detail && match.marginal < marginal)
      {
        r.reason = "partial-reference";
        return r;
      }
      if (!relative && r.last[i] && e.ns - r.last[i] <= RECENT && match.repeated &&
          ((match.detail < detail && match.marginal <= marginal + detail) ||
           match.marginal + std::max(match.detail, detail) < marginal))
      {
        relative = true;
        break;
      }
    }
    const double weight =
        relative ? Correct(x, h, d, noise, 0., std::hypot(r.shared, p.shared))
                 : Correct(x, h, d, noise, crossView ? r.shared : 0., crossView ? p.shared : 0.);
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
  auto& match = r.matches[index];
  // One skipped 15 Hz exposure separates two actual matches by
  // 133.3 ms. Allow rounding to 135 ms only for forming the pair.
  // A miss clears previous. RECENT still limits the last supporting
  // observation and every bit of the public camera mask to 100 ms.
  constexpr int64_t pairInterval = 135000000;
  const bool repeated = previous && e.ns - previous <= pairInterval && match.detail > 0;
  match = fragment ? Result::Match{}
                   : Result::Match{Square(p.scale), Square(p.scale) + Square(p.shared), repeated};
  r.last[index] = e.ns;
  x.views = 0;
  for (size_t i = 0; i < r.last.size(); i++)
    if (r.last[i] && e.ns - r.last[i] <= RECENT)
      x.views |= 1 << i;
  x.time = e.ns * 1e-9;
  x.observedNs = e.ns;
  r.state = x;
  r.pending.reset();
  r.reason = e.source == 8   ? (m_independentDepth ? "changed-shell" : "volume")
             : e.source == 1 ? "side"
                             : (e.source == 4 && p.scale == .006 ? "end" : "stripe");
  if (!fragment)
    r.anchorNs = e.ns;
  else
    r.reason = "partial-panel";
  const auto& measured = e.peaks[choice];
  r.measurementVariance = Square(measured.scale) + Square(measured.shared);
  r.selected = choice;
  return r;
}

bool OpticalHistory::Insert(const OpticalEvent& e)
{
  const Key key{e.ns, e.source};
  if ((e.provisional && e.source != 4 && e.source != 16) || e.ns <= 0 || key <= m_cut ||
      e.count < 0 || e.count > 2 || !std::has_single_bit(e.source) || e.source > 16 ||
      (!m_log.empty() && m_log.rbegin()->first.first - e.ns > LAG))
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
  {
    // Substitute a later exact registration at the same exposure.
    // Rewind all subsequent decisions, never add a second correction.
    if (e.provisional || !it->second.event.provisional)
      return false;
    it->second.event = e;
  }
  Replay(it);
  while (m_log.size() > CAP || m_log.rbegin()->first.first - m_log.begin()->first.first > LAG)
  {
    // Never freeze an unresolved camera hold into the replay base
    if (m_log.begin()->second.event.provisional)
    {
      m_cut = m_log.begin()->first;
      Replay(m_log.erase(m_log.begin()));
      continue;
    }
    m_base = m_log.begin()->second.result;
    m_cut = m_log.begin()->first;
    m_log.erase(m_log.begin());
  }
  return true;
}
bool OpticalHistory::Retract(int64_t ns, uint8_t source)
{
  auto it = m_log.find({ns, source});
  if (it == m_log.end() || !it->second.event.provisional)
    return false;
  Replay(m_log.erase(it));
  return true;
}
void OpticalHistory::Replay(Log::iterator it)
{
  Result previous = it == m_log.begin() ? m_base : std::prev(it)->second.result;
  for (; it != m_log.end(); ++it)
  {
    auto& row = it->second;
    previous = row.result = Step(previous, row.event);
  }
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
  State x = Motion().Step(*r.state, r.state->observedNs, ns).Advance(*r.state, ns);
  x.cov(0, 0) += Square(r.shared);
  if (x.cov(0, 0) > Square(.36))
    return reject("uncertain");
  if (decision)
    *decision = "publish";
  return x;
}
} // namespace OASIS::TRAIN
