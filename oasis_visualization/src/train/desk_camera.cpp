/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "desk_camera.hpp"

#include <opencv2/core.hpp>

namespace OASIS::TRAIN
{
using namespace std::chrono_literals;
std::optional<DeskPlacement> DeskPlacement::Solve(const cv::Affine3d& optical,
                                                  const cv::Vec3d& anchor)
{
  using V = cv::Vec3d;
  const auto r = optical.rotation();
  // Reject reflections and nonrigid inputs to the kit's rotation tolerance
  if (!cv::checkRange(optical.matrix) || !cv::checkRange(anchor) || cv::determinant(r) < 0 ||
      cv::norm(r.t() * r - cv::Matx33d::eye()) > 1e-7)
    return {};
  const V up(0, 0, 1);
  V forward = r * V(0, 0, 1);
  V hinge = up.cross(forward);
  // Within a microradian of vertical, projected optical left is the
  // stable reference for the seated user's right along the hinge
  if (cv::norm(hinge) < 1e-6)
  {
    const V left = r * V(-1, 0, 0);
    hinge = cv::normalize(left - up * left.dot(up));
    forward = cv::normalize(forward - hinge * forward.dot(hinge));
  }
  else
    hinge = cv::normalize(hinge);

  auto axes = [hinge](const V& y, const V& z)
  { return cv::Matx33d(hinge[0], y[0], z[0], hinge[1], y[1], z[1], hinge[2], y[2], z[2]); };
  const auto base = axes(up, hinge.cross(up));
  const auto panel = axes(forward.cross(hinge), forward);
  const auto origin = optical.translation() - panel * anchor;
  return DeskPlacement{cv::Affine3d(base, origin), cv::Affine3d(panel, origin)};
}

void DeskHistory::Reset(Time revision)
{
  m_samples.clear();
  m_revision = revision;
}

void DeskHistory::Add(Time stamp, const cv::Affine3d& pose)
{
  if (stamp < m_revision || !cv::checkRange(pose.matrix))
    return;
  m_samples.insert_or_assign(stamp, pose);
  // Two mobile hold periods at 15 Hz plus out-of-order and burst margin
  while (m_samples.size() > 32)
    m_samples.erase(m_samples.begin());
}

std::optional<DeskHistory::Sample> DeskHistory::At(Time exposure) const
{
  const auto next = m_samples.upper_bound(exposure);
  if (next == m_samples.begin())
    return {};
  const auto& [t, a] = *std::prev(next);
  const auto age = exposure - t;
  if (age > 750ms)
    return {};
  if (age == 0ns || next == m_samples.end() || next->first - t >= 300ms)
    return Sample{t, a};
  const auto& b = next->second;
  const double u = double(age.count()) / (next->first - t).count();
  const auto omega = cv::Affine3d(a.rotation().t() * b.rotation()).rvec();
  return Sample{t, cv::Affine3d(a.rotation() * cv::Affine3d(omega * u).rotation(),
                                (1 - u) * a.translation() + u * b.translation())};
}
} // namespace OASIS::TRAIN
