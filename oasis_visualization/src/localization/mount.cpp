/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "exposure.hpp"
#include "tag_internal.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>


namespace OASIS::LOCALIZATION
{
namespace
{
using Group = std::vector<Print>;
using Fix = std::optional<Estimate>;

using detail::Difference;
using detail::Peak;

cv::Point2d Centroid(const Print& p)
{
  return std::accumulate(p.uv.begin(), p.uv.end(), cv::Point2d{}) * .25;
}
// Vertical translation is the one driven axis of a standing desk.
// Solve its scalar normal equation against the actual rays in T0.
// A bump or change of inclination must still pass every image gate.
std::optional<double> Lift(const Estimate& base, const Group& prints, const cv::Matx33d& k)
{
  const auto view = base.pose.inv();
  const auto direction = k * view.rotation() * cv::Vec3d(0, 0, -1);
  double shift = 0;
  // Three relinearizations cover depth change along an inclined axis
  for (int iteration = 0; iteration < 3; ++iteration)
  {
    double information = 0, score = 0;
    for (const auto& p : prints)
      for (size_t j = 0; j < p.xyz.size(); ++j)
      {
        const auto q = k * (view * cv::Vec3d(p.xyz[j])) + shift * direction;
        if (!(q[2] > 0))
          return {};
        const cv::Point2d uv(q[0] / q[2], q[1] / q[2]);
        const auto derivative =
            (cv::Point2d(direction[0], direction[1]) - direction[2] * uv) / q[2];
        score += derivative.dot(p.uv[j] - uv);
        information += derivative.dot(derivative);
      }
    if (!(information > 0))
      return {};
    shift += score / information;
  }
  return shift;
}

} // namespace

std::optional<Estimate> CameraMount::Predict(int64_t stamp,
                                             bool movable,
                                             std::optional<Tilt> gravity) const
{
  if (!m_reference || stamp <= m_stamp)
    return {};
  const double dt = (stamp - m_stamp) * 1e-9;
  // Reachability allowances for a displaced mount, not measured speeds.
  // Expire movable predictions after two frames and fixed ones at 250 ms.
  if (dt > (movable ? .135 : .25))
    return {};
  auto prediction = *m_reference;
  prediction.covariance += m_axisError;
  ExposureHistory::Expand(prediction, stamp - m_stamp, movable);
  if (gravity)
    if (auto a = CameraTilt(prediction))
      if (std::pow(gravity->radians - a->radians, 2) > 9 * (gravity->variance + a->variance))
        return {};
  return prediction;
}

Fix CameraMount::Observe(const Group& prints,
                         const cv::Matx33d& k,
                         double tolerance,
                         std::optional<Tilt> gravity,
                         int64_t stamp,
                         bool movable,
                         const std::vector<cv::Vec4d>& boundaries)
{
  m_report = {};
  m_state = Registration::Unavailable;
  m_innovation = 0;
  m_inliers.clear();
  if (stamp < 0 || (stamp && stamp <= m_last))
    return {};
  if (k != m_k)
  {
    *this = {};
    m_k = k;
  }
  if (m_last != m_stamp)
    m_height.reset();
  m_last = stamp;
  const auto prior = stamp ? Predict(stamp, movable, gravity) : m_reference;
  constexpr double lensSigma = .5;
  const auto lens = cv::Matx44d::eye() * lensSigma;
  // Keep the original current-exposure consensus and all planar hypotheses.
  // A prior may disambiguate a weak print only within the prediction lease.
  const bool untimed = !stamp && prior;
  auto fix = RegisterTags(prints, k, tolerance, m_report, gravity, untimed ? &*prior : nullptr,
                          lens, boundaries);
  if (!fix && prior && prints.size() == 1)
  {
    fix = RegisterTags(prints, k, tolerance, m_report, gravity, &*prior, lens, boundaries);
    if (fix)
    {
      m_state = Registration::Confirmed;
      m_inliers.push_back(0);
    }
    return fix;
  }
  if (!fix)
    return {};
  Group accepted;
  for (size_t i = 0; i < prints.size(); ++i)
    if (m_report.peak[i] <= tolerance)
    {
      accepted.push_back(prints[i]);
      m_inliers.push_back(i);
    }
  m_state = Registration::Observed;
  if (!stamp)
  {
    if (!prior || prints.size() > 1 || Peak(prints.front(), k, *prior) > tolerance)
      m_reference = fix;
    return fix;
  }

  // For a stationary camera, repeated projections of one corner have the
  // same mean. Compress only its pixel samples. The landmark, survey modes
  // and lens enter the joint normal equations once. Keep the single-frame
  // detector floor because repeat errors need not be independent.
  const auto same = [](const Print& p)
  { return [&p](const Track& a) { return a.mean.xyz == p.xyz; }; };
  size_t common = 0, moving = 0;
  // A centroid averages four half-pixel coordinates. Test at two such
  // scales on the movable mount, three on a nominally fixed one.
  const double threshold = movable ? .5 : .75;
  // One to two seconds of influence at the nominal 15 Hz. This cap
  // bounds the memory of slow corner bias, never the motion response.
  const int horizon = movable ? 16 : 32;
  for (const auto& p : accepted)
  {
    const auto it = std::find_if(m_tracks.begin(), m_tracks.end(), same(p));
    if (it == m_tracks.end())
      continue;
    ++common;
    auto& a = *it;
    const auto d = Centroid(p) - Centroid(a.mean);
    m_innovation = std::max(m_innovation, cv::norm(d));
    // Reject alternating readout jitter. A large one-frame displacement
    // or consistent offsets on two adjacent fixes release the static model.
    if (cv::norm(d) > tolerance || (m_moving && cv::norm(d) > threshold) ||
        (a.stamp == m_stamp && d.dot(a.residual) > threshold * threshold))
      ++moving;
  }

  bool displaced = common && moving * 2 > common;
  bool tilted = false;
  if (m_reference && gravity)
    if (auto tilt = CameraTilt(*m_reference))
      tilted =
          std::pow(gravity->radians - tilt->radians, 2) > 9 * (gravity->variance + tilt->variance);

  displaced |= tilted;

  // Partial occlusion can move one corner enough to invalidate the
  // old projection even though its centroid barely changed. Require an
  // independently resolved majority before dropping this whole sheet.
  // Never use the old estimate alone to confirm a conflicted pair.
  if (prior && !displaced && m_innovation < threshold)
  {
    Group stable;
    for (const auto& p : accepted)
      if (Peak(p, k, *prior) <= tolerance)
        stable.push_back(p);
    if (stable.size() < accepted.size() && 2 * stable.size() > accepted.size())
    {
      TagReport test;
      auto subset = RegisterTags(stable, k, tolerance, test, gravity, nullptr, lens, boundaries);
      if (subset &&
          std::all_of(test.peak.begin(), test.peak.end(), [&](double x) { return x <= tolerance; }))
      {
        accepted = std::move(stable);
        // Keep original per-print errors for diagnosis, including the
        // rejected quad. Advertise only the actual remaining inlier keys.
        m_inliers.erase(std::remove_if(m_inliers.begin(), m_inliers.end(), [&](size_t i)
                                       { return Peak(prints[i], k, *prior) > tolerance; }),
                        m_inliers.end());
        fix = subset;
      }
    }
  }

  const auto supports = [&](const Estimate& estimate)
  {
    const auto eye = estimate.pose.translation();
    return std::all_of(accepted.begin(), accepted.end(),
                       [&](const Print& p) { return Peak(p, k, estimate) <= tolerance; }) &&
           std::all_of(boundaries.begin(), boundaries.end(), [&](const auto& plane)
                       { return plane.dot(cv::Vec4d(eye[0], eye[1], eye[2], 1)) >= 0; });
  };

  // After a gap an independent fresh solve is mandatory. Reuse stationary
  // evidence only when the returning image also supports the old projection.
  if (!displaced && m_reference &&
      ((prior && common) || std::all_of(accepted.begin(), accepted.end(), [&](const Print& p)
                                        { return Peak(p, k, *m_reference) <= tolerance; })))
  {
    auto tracks = m_tracks;
    for (const auto& p : accepted)
    {
      auto it = std::find_if(tracks.begin(), tracks.end(), same(p));
      if (it == tracks.end())
      {
        tracks.push_back({p, {}, stamp, 1});
        continue;
      }
      auto& a = *it;
      a.stamp = stamp;
      a.residual = Centroid(p) - Centroid(a.mean);
      a.samples = std::min(horizon, a.samples + 1);
      for (size_t j = 0; j < p.uv.size(); ++j)
        a.mean.uv[j] += (p.uv[j] - a.mean.uv[j]) / double(a.samples);
    }
    Group factors;
    for (const auto& a : tracks)
      // A transient new sheet contributes immediately but one sighting
      // must not keep pulling the mount for the rest of the session.
      if (a.samples > 1 || a.stamp == stamp)
        factors.push_back(a.mean);
    auto target = detail::FitMeans(factors, k, tolerance);
    if (target)
    {
      // Limit sudden reweighting when a new baseline becomes visible.
      // Moment-match the two correlated hypotheses on the local tangent.
      // The convex covariance plus between-mode spread never assumes that
      // a previous posterior is an independent measurement.
      const auto delta = Difference(*target, *m_reference);
      const double gain = 1. / horizon;
      const cv::Vec3d turn(delta[3], delta[4], delta[5]);
      const auto& old = *m_reference;
      Estimate candidate;
      candidate.pose = cv::Affine3d(cv::Affine3d(gain * turn).rotation() * old.pose.rotation(),
                                    old.pose.translation() + gain * cv::Vec3d(delta.val));
      candidate.covariance = (1 - gain) * old.covariance + gain * target->covariance +
                             (gain * (1 - gain)) * (delta * delta.t());
      if (old.shared.size() == target->shared.size())
        for (size_t i = 0; i < old.shared.size(); ++i)
          candidate.shared.push_back((1 - gain) * old.shared[i] + gain * target->shared[i]);
      if (supports(candidate))
      {
        m_state = Registration::Filtered;
        fix = std::move(candidate);
        m_tracks = std::move(tracks);
      }
    }
  }
  if (movable && prior && !tilted && m_state != Registration::Filtered && common)
  {
    if (const auto lift = Lift(*m_reference, accepted, k))
    {
      auto axis = *m_reference;
      auto eye = axis.pose.translation();
      const double measured = eye[2] + *lift;
      // A two-tap FIR cancels alternating vertical readout error with
      // half an exposure interval of delay. Never cross a missing fix.
      eye[2] = m_height ? .5 * (measured + *m_height) : measured;
      axis.pose.translation(eye);
      if (!supports(axis))
      {
        eye[2] = measured;
        axis.pose.translation(eye);
      }
      if (supports(axis))
      {
        // Preserve the common anchor and transport past pixel means to
        // the translated camera without treating them as new observations.
        auto history = m_tracks;
        const auto from = m_reference->pose.inv();
        const auto to = axis.pose.inv();
        for (auto& a : history)
        {
          a.residual = {};
          for (size_t j = 0; j < a.mean.xyz.size(); ++j)
          {
            const cv::Vec3d x(a.mean.xyz[j]);
            const auto u = k * (from * x), v = k * (to * x);
            if (!(u[2] > 0 && v[2] > 0))
              continue;
            a.mean.uv[j] += cv::Point2d(v[0] / v[2] - u[0] / u[2], v[1] / v[2] - u[1] / u[2]);
          }
        }
        m_tracks = std::move(history);
        m_state = Registration::Moving;
        m_height = measured;
        m_moving = true;
        m_reference = axis;
        m_stamp = stamp;
        // Bound disagreement with the unconstrained observation at this
        // exposure only. It is not fresh evidence for the next exposure.
        const auto delta = Difference(*fix, axis);
        m_axisError = delta * delta.t() + fix->covariance;
        axis.covariance += m_axisError;
        return axis;
      }
    }
  }
  m_axisError = {};
  m_height.reset();
  if (m_state != Registration::Filtered)
  {
    if (displaced)
      m_state = Registration::Moving;
    m_tracks.clear();
    for (const auto& p : accepted)
      m_tracks.push_back({p, {}, stamp, 1});
  }
  m_moving = displaced;
  m_reference = fix;
  m_stamp = stamp;
  return fix;
}
} // namespace OASIS::LOCALIZATION
