/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "smoother.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace OASIS::TRAIN
{
OpticalKnot OpticalSmoother::Knot(const OpticalHistory::Result& r, uint8_t source)
{
  if (!r.state || r.selected < 0)
    throw std::invalid_argument("No optical correction");
  const auto& x = *r.state;
  return {x.observedNs, r.segmentNs, x,  x,      r.shared, r.shared,
          x.observedNs, {},          {}, source, x.views};
}

void OpticalSmoother::Smooth(std::span<OpticalKnot> rows, const OpticalMotion& motion)
{
  for (size_t n = rows.size(); n > 0; --n)
  {
    auto& a = rows[n - 1];
    a.smoothed = a.filtered;
    a.through = a.filtered.observedNs;
    a.sources = a.filtered.views;
    a.envelope = a.shared;
    a.gain = {};
    a.nextCross.reset();
    if (n == rows.size())
      continue;
    const auto& b = rows[n];
    if (b.ns < a.ns)
      throw std::invalid_argument("Nonmonotone optical checkpoints");
    if (a.segment != b.segment)
      continue;
    const auto step = motion.Step(a.filtered, a.ns, b.ns);
    const auto prior = step.Advance(a.filtered, b.ns);
    cv::Matx22d jt;
    if (!cv::solve(prior.cov, step.Cross(a.filtered).t(), jt, cv::DECOMP_CHOLESKY))
      throw std::domain_error("Singular optical prediction");
    a.gain = jt.t();
    a.nextCross = b.smoothed.cov * jt;
    a.smoothed.mean += a.gain * (b.smoothed.mean - prior.mean);

    // Conditional plus transported covariance, avoiding subtraction of
    // nearly equal matrices for simultaneous or precise observations
    const auto residual = cv::Matx22d::eye() - a.gain * step.f;
    auto& cov = a.smoothed.cov;
    cov =
        residual * a.filtered.cov * residual.t() + a.gain * (step.q + b.smoothed.cov) * a.gain.t();
    cov = (cov + cov.t()) * .5;
    a.through = b.through;
    a.sources |= b.sources;
    a.envelope = std::max(a.envelope, b.envelope);
  }
}

std::vector<OpticalKnot> OpticalSmoother::Corrections(const OpticalHistory& history,
                                                      int64_t ns,
                                                      uint8_t source,
                                                      int64_t throughNs)
{
  std::vector<OpticalKnot> rows;
  const auto& log = history.m_log;
  auto it = log.find({ns, source});
  if (it == log.end() || it->second.result.selected < 0)
    return rows;
  const auto segment = it->second.result.segmentNs;
  for (; it != log.end() && it->first.first <= throughNs; ++it)
  {
    const auto& r = it->second.result;
    if (r.segmentNs != segment)
      break;
    if (r.selected >= 0)
      rows.push_back(Knot(r, it->first.second));
  }
  Smooth(rows, history.Motion());
  return rows;
}

std::optional<OpticalKnot> OpticalSmoother::At(const OpticalHistory& history,
                                               int64_t ns,
                                               int64_t throughNs,
                                               const char** reason)
{
  auto fail = [&](const char* why) -> std::optional<OpticalKnot>
  {
    if (reason)
      *reason = why;
    return {};
  };
  if (throughNs < ns)
    return fail("negative-lag");
  const auto& log = history.m_log;
  auto next = log.upper_bound({ns, 255});
  if (next == log.begin())
    return fail(history.m_cut.first ? "history-expired" : "no-history");
  const auto& r = std::prev(next)->second.result;
  if (!r.state)
    return fail("uninitialized");
  const char* why{};
  const auto causal = history.At(ns, &why);
  const auto& x = *r.state;
  const auto prior = history.Motion().Step(x, x.observedNs, ns).Advance(x, ns);
  std::vector<OpticalKnot> rows{
      {ns, r.segmentNs, prior, prior, r.shared, r.shared, x.observedNs, {}, {}, 0, x.views}};
  for (; next != log.end() && next->first.first <= throughNs; ++next)
  {
    const auto& later = next->second.result;
    if (later.segmentNs != r.segmentNs)
      break;
    if (later.selected >= 0)
      rows.push_back(Knot(later, next->first.second));
  }
  if (!causal && rows.size() == 1)
    return fail(why);
  Smooth(rows, history.Motion());
  if (reason)
    *reason = rows.size() == 1 ? "causal" : "smoothed";
  return rows.front();
}
} // namespace OASIS::TRAIN
