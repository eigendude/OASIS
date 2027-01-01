/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "hallway_view.hpp"

#include "localization/exposure.hpp"

#include <algorithm>
#include <cmath>

namespace OASIS::TRAIN
{
namespace
{
// Two 10 Hz periods, as for Hallway tilt. A gap ends the quiet interval.
constexpr int64_t FORCE_AGE = 200'000'000;
// Two RGB periods including timestamp jitter, as for local registration
constexpr int64_t IMAGE_AGE = 135'000'000;

// The KXUD9 bridge allows two counts of scatter at 819 counts/g per
// axis. Use six times the two-reading quadrature scale as a change
// threshold in m/s², not a statistical claim about motion. Offset and
// gain are shared across the two readings. Keep the reference fixed.
const double FORCE_CHANGE = 6 * std::sqrt(2.) * 2 * 9.80665 / 819.;

using Camera = LOCALIZATION::Estimate;

// Half-pixel detector floor on the rectified RGB grid
constexpr double CORNER_FLOOR = .5;

// A foreground boundary can cut across one edge of the paper. If the
// opposite edge stayed fixed and the two ends of this edge jumped to
// opposite sides of its original line, treat the detection as missing.
// A coherent shift, a flipped print or an invalid quad must still veto.
bool ClippedEdge(const Quad& anchor, const Quad& now)
{
  for (size_t i = 0; i < 4; ++i)
  {
    const auto& p = now[i];
    if (!(p.x >= 0 && p.x < 1920 && p.y >= 0 && p.y < 1080))
      return false;
    const auto turn = [i](const Quad& q)
    { return (q[(i + 1) % 4] - q[i]).cross(q[(i + 2) % 4] - q[i]); };
    if (!(turn(anchor) * turn(now) > 0))
      return false;
  }
  for (size_t i = 0; i < 4; ++i)
  {
    const size_t j = (i + 1) % 4, k = (i + 2) % 4, l = (i + 3) % 4;
    if (cv::norm(now[k] - anchor[k]) > CORNER_FLOOR || cv::norm(now[l] - anchor[l]) > CORNER_FLOOR)
      continue;
    const auto edge = anchor[j] - anchor[i];
    const double a = edge.cross(now[i] - anchor[i]);
    const double b = edge.cross(now[j] - anchor[j]);
    // Cross products are signed normal displacements times edge length
    if (a * b < 0 && std::min(std::abs(a), std::abs(b)) > CORNER_FLOOR * cv::norm(edge))
      return true;
  }
  return false;
}

} // namespace

void HallwayView::Cancel(int64_t ns)
{
  m_camera.reset();
  m_anchor.clear();
  m_rejected = std::max(m_rejected, ns);
}

void HallwayView::Force(int64_t ns, const cv::Vec3d& up, const cv::Matx33d& covariance)
{
  // Share the optical-frame direction, magnitude and covariance checks
  const bool valid = ns > m_force && LOCALIZATION::Inclination(up, covariance).has_value();
  if (!valid || !m_up || ns - m_force > FORCE_AGE || cv::norm(up - *m_up) > FORCE_CHANGE)
  {
    if (m_up || !valid)
      Cancel(std::max(ns, m_force));
    m_up = valid ? std::optional(up) : std::nullopt;
    m_quietSince = ns;
  }
  m_force = std::max(ns, m_force);
}

void HallwayView::Observe(const Scene& scene,
                          int64_t ns,
                          const Corners& corners,
                          const std::optional<Camera>& measured)
{
  if (ns <= 0 || ns < m_rejected || (m_camera && ns <= m_camera->source))
    return;
  size_t count = 0, slot = 0;
  for (size_t i = 0; i < corners.size(); ++i)
    if (corners[i] && scene.prints.at(i).reference)
    {
      ++count;
      slot = i;
    }

  if (!count)
    return;
  const bool quiet = m_up && ns >= m_force && ns - m_force <= FORCE_AGE && m_force > m_quietSince;
  const bool agrees = m_camera && ConfirmsHallway(scene, corners, m_camera->camera.pose.inv());
  auto camera = measured;
  if (count == 1)
  {
    const auto& quad = *corners[slot];
    if (m_camera && quiet && m_camera->stationary && m_anchor[slot] &&
        ClippedEdge(*m_anchor[slot], quad))
      return;
    if (agrees && quiet && m_camera->stationary)
    {
      // Compare with the original pixels, never a sliding reference.
      // Partial occlusion can pull one corner off its edge. Keep the
      // three other corners within the half-pixel detector floor. All
      // four must still pass the absolute projection check above.
      if (!m_anchor[slot])
        m_anchor[slot] = quad;
      size_t displaced = 0;
      for (size_t i = 0; i < quad.size(); ++i)
        if (cv::norm(quad[i] - (*m_anchor[slot])[i]) > CORNER_FLOOR)
          ++displaced;
      if (displaced <= 1)
        return;
    }
    // A singleton can disprove stationarity. It cannot replace the
    // independent pair even when a prior picks one planar branch.
    Cancel(ns);
    return;
  }
  // A display can receive the ink before the pose topic. Resolve only
  // a complete pair using the same joint solver, never an older view.
  if (!camera)
  {
    Camera independent;
    if (RegisterHallway(scene, corners, {}, &independent))
      camera = independent;
  }
  if (!camera || !ConfirmsHallway(scene, corners, camera->pose.inv()))
  {
    Cancel(ns);
    return;
  }
  if (m_camera && !agrees)
    m_rejected = std::max(m_rejected, ns - 1);
  m_camera = Sample{*camera, ns, quiet};
  m_anchor = corners;
}

std::optional<HallwayView::Sample> HallwayView::At(int64_t ns)
{
  if (!m_camera || ns < m_camera->source)
    return {};
  // A stationary display uses the uninterrupted force interval. Neither
  // the IMU nor an agreeing singleton advances the visual source time.
  const bool expired = m_camera->stationary ? !m_up || ns < m_force || ns - m_force > FORCE_AGE
                                            : ns - m_camera->source > IMAGE_AGE;
  if (expired)
  {
    Cancel(ns);
    return {};
  }
  if (m_camera->source < m_rejected)
    return {};
  auto result = *m_camera;
  LOCALIZATION::ExposureHistory::Expand(result.camera, ns - result.source, false);
  return result;
}
} // namespace OASIS::TRAIN
