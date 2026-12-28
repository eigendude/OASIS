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

// These display candidates have already passed the winding, depth,
// boundary, rank and corner checks. The tracker requires additional
// precision in position and angle. Preserve both modes' spread here.
std::optional<Camera> Single(const Scene& scene,
                             const Corners& corners,
                             const std::optional<cv::Matx33d>& previous)
{
  HallwayFit evidence;
  Camera camera;
  if (RegisterHallway(scene, corners, {}, &camera, nullptr, 0, &evidence))
    return camera;
  const auto& report = evidence.independent;
  if (report.modes.size() != 1 || report.modes.front().empty() ||
      (report.result != "position_uncertainty" && report.result != "angular_uncertainty" &&
       report.result != "planar_ambiguity"))
    return {};
  const auto& modes = report.modes.front();
  camera = modes.front();
  if (modes.size() == 2)
  {
    const auto& other = modes.back();
    if (report.ambiguous)
    {
      if (!previous)
        return {};
      // On a planar tie require the previous view to lie within half
      // the angular separation of exactly one branch.
      const auto angle = [](const cv::Matx33d& a, const Camera& b)
      { return cv::norm(cv::Affine3d(a.t() * b.pose.rotation()).rvec()); };
      const double half = .5 * angle(camera.pose.rotation(), other);
      if (angle(*previous, other) < half)
        camera = other;
      else if (!(angle(*previous, camera) < half))
        return {};
    }
    const auto d = modes[0].pose.translation() - modes[1].pose.translation();
    const auto w = cv::Affine3d(modes[0].pose.rotation() * modes[1].pose.rotation().t()).rvec();
    const LOCALIZATION::Vector spread(d[0], d[1], d[2], w[0], w[1], w[2]);
    camera.covariance += spread * spread.t();
  }
  return camera;
}

// At the transition to one sheet, a subpixel survey residual can
// otherwise move distant rails visibly. Retain only the inlier offsets
// of a simultaneous joint estimate on the same rectified pixel grid.
Corners Offsets(const Scene& scene, const Corners& input, const Camera& camera)
{
  Corners result(input.size());
  const auto view = camera.pose.inv();
  for (size_t slot = 0; slot < input.size(); ++slot)
  {
    if (!input[slot] || !scene.prints[slot].reference)
      continue;
    Corners one(input.size());
    one[slot] = input[slot];
    if (!ConfirmsHallway(scene, one, view))
      continue;
    auto& delta = result[slot].emplace();
    for (size_t j = 0; j < delta.size(); ++j)
    {
      const auto p =
          scene.hallwayK * (view * cv::Vec3d(scene.hallwayTags.ptr<double>(4 * slot + j)));
      delta[j] = cv::Point2d(p[0] / p[2], p[1] / p[2]) - (*input[slot])[j];
    }
  }
  return result;
}
} // namespace

void HallwayView::Cancel(int64_t ns)
{
  if (m_camera && (m_hold || ns - m_camera->source <= IMAGE_AGE))
  {
    m_hint = m_camera->camera.pose.rotation();
    m_hintUntil = ns + IMAGE_AGE;
  }
  m_directUntil = 0;
  m_camera.reset();
  m_anchor.clear();
  m_hold = false;
  m_rejected = std::max(m_rejected, ns);
}

void HallwayView::Force(int64_t ns, const cv::Vec3d& up, const cv::Matx33d& covariance)
{
  // Share the optical-frame direction, magnitude and covariance checks
  const bool valid = ns > m_force && LOCALIZATION::Inclination(up, covariance).has_value();
  if (!valid || !m_up || ns - m_force > FORCE_AGE || cv::norm(up - *m_up) > FORCE_CHANGE)
  {
    if (valid && m_camera && ns <= m_directUntil)
    {
      // An IMU report can fall between the RGB exposure and its depth
      // frame. End the hold immediately, but let that live quad draw
      // until the next 15 Hz opportunity unless we see a miss first.
      m_hold = false;
      m_rejected = std::max(m_rejected, ns);
    }
    else if (m_up || !valid)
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
  m_directUntil = 0;
  if (!count)
    return;
  const bool quiet = m_up && ns >= m_force && ns - m_force <= FORCE_AGE && m_force > m_quietSince;
  const bool agrees = m_camera && ConfirmsHallway(scene, corners, m_camera->camera.pose.inv());
  auto camera = measured;
  if (count == 1)
  {
    const auto& quad = *corners[slot];
    if (agrees && quiet && m_hold)
    {
      // Compare with the original pixels, never a sliding reference.
      // A half-pixel detector floor suppresses corner jitter at rest.
      if (!m_anchor[slot])
        m_anchor[slot] = quad;
      double peak = 0;
      for (size_t i = 0; i < quad.size(); ++i)
        peak = std::max(peak, cv::norm(quad[i] - (*m_anchor[slot])[i]));
      if (peak <= .5)
        return;
    }
    // Even a current optical_pose can be a conditional confirmation of
    // the old pose. Solve the new quad immediately, without a dwell.
    std::optional<cv::Matx33d> previous;
    if (m_camera && (m_hold || ns - m_camera->source <= IMAGE_AGE))
      previous = m_camera->camera.pose.rotation();
    else if (ns <= m_hintUntil)
      previous = m_hint;
    camera = Single(scene, corners, previous);
    if (camera && slot < m_offsets.size() && m_offsets[slot])
    {
      auto corrected = corners;
      for (size_t j = 0; j < quad.size(); ++j)
        (*corrected[slot])[j] += (*m_offsets[slot])[j];
      const auto aligned = Single(scene, corrected, previous);
      if (aligned && ConfirmsHallway(scene, corners, aligned->pose.inv()))
      {
        // Do not count the adjusted fit as independent information.
        // Preserve the raw uncertainty and the full correction spread.
        const auto d = aligned->pose.translation() - camera->pose.translation();
        const auto w = cv::Affine3d(aligned->pose.rotation() * camera->pose.rotation().t()).rvec();
        const LOCALIZATION::Vector shift(d[0], d[1], d[2], w[0], w[1], w[2]);
        camera->covariance += shift * shift.t();
        camera->pose = aligned->pose;
      }
    }
  }
  else if (camera)
    m_offsets = Offsets(scene, corners, *camera);
  if (!camera)
  {
    Cancel(ns);
    return;
  }
  if (m_camera && (!agrees || count == 1))
    m_rejected = std::max(m_rejected, ns - 1);
  m_camera = Sample{*camera, ns, count == 1};
  // Half of the two-frame image allowance covers one RGB period
  if (count == 1)
    m_directUntil = ns + IMAGE_AGE / 2;
  m_anchor = corners;
  m_hold = quiet;
}

std::optional<HallwayView::Sample> HallwayView::At(int64_t ns)
{
  if (!m_camera || ns < m_camera->source)
    return {};
  if (m_hold && (!m_up || ns < m_force || ns - m_force > FORCE_AGE))
    Cancel(ns);
  if (!m_camera || (!m_hold && ns - m_camera->source > IMAGE_AGE) ||
      (m_camera->source < m_rejected && ns > m_directUntil))
    return {};
  auto result = *m_camera;
  LOCALIZATION::ExposureHistory::Expand(result.camera, ns - result.source, false);
  return result;
}
} // namespace OASIS::TRAIN
