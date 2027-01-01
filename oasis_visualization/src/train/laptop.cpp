/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "laptop.hpp"

#include <cmath>

namespace OASIS::TRAIN
{
using namespace std::chrono_literals;
namespace
{
bool Rigid(const cv::Affine3d& t)
{
  const auto r = t.rotation();
  return cv::checkRange(t.matrix) && cv::determinant(r) > 0 &&
         cv::norm(r.t() * r - cv::Matx33d::eye()) < 1e-7;
}
} // namespace
cv::Affine3d Laptop::Panel() const
{
  // The GLB panel is upright at a right angle from closed
  return base * cv::Affine3d(cv::Vec3d(CV_PI / 2 - opening, 0, 0));
}
bool Laptop::Valid() const
{
  // At most three missing Desk periods and one 10 Hz angle period
  return visual > 0ns && lid > 0ns && stamp >= visual && stamp >= lid && stamp - visual <= 200ms &&
         stamp - lid <= 100ms && !calibration.empty() && opening >= 0 && opening <= CV_PI &&
         Rigid(base) && Rigid(optical);
}
std::optional<Laptop> Laptop::FromAngle(
    Time exposure, const cv::Affine3d& camera, Time lidTime, double angle, const cv::Vec3d& anchor)
{
  if (!Rigid(camera) || !cv::checkRange(anchor) || !(angle >= 0 && angle <= CV_PI))
    return {};
  const auto panel = camera.rotation() * cv::Matx33d(-1, 0, 0, 0, -1, 0, 0, 0, 1);
  const auto base = panel * cv::Affine3d(cv::Vec3d(angle - CV_PI / 2, 0, 0)).rotation();
  const cv::Affine3d hinge(base, camera.translation() - panel * anchor);
  Laptop result{exposure, exposure, lidTime, 0, "visual+nominal-encoder", hinge, camera, angle};
  if (!result.Valid())
    return {};
  return result;
}

std::optional<Laptop> Laptop::Infer(Time time,
                                    const cv::Affine3d& camera,
                                    const cv::Affine3d& hinge,
                                    const cv::Vec3d& anchor)
{
  if (!Rigid(camera) || !Rigid(hinge) || !cv::checkRange(anchor))
    return {};
  const auto relative = hinge.rotation().t() * camera.rotation();
  // Optical forward is panel +Z. Project out the hinge component.
  const double angle = CV_PI / 2 - std::atan2(-relative(1, 2), relative(2, 2));
  Laptop inferred{time, time, time, 0, "visual+independent-base", hinge, camera, angle};
  const auto panel = inferred.Panel();
  // Refuse inconsistent hinge/lens pairs beyond a 1 cm display allowance
  // or its equivalent angular mismatch across a 20 cm panel
  if (!inferred.Valid() || std::abs(relative(0, 2)) > .05 ||
      cv::norm(panel * anchor - camera.translation()) > .01)
    return {};
  return inferred;
}
void LaptopHistory::Add(const Laptop& s)
{
  if (!s.Valid())
    return;
  if (!m_states.empty())
  {
    const auto& last = m_states.rbegin()->second;
    if (s.stamp <= last.stamp)
      return;
    if (s.generation != last.generation || s.calibration != last.calibration)
      m_states.clear();
  }
  m_states.emplace(s.stamp, s);
  // Bound a second of display history at 120 Hz
  while (m_states.size() > 120)
    m_states.erase(m_states.begin());
}
std::optional<Laptop> LaptopHistory::At(Time exposure) const
{
  const auto next = m_states.upper_bound(exposure);
  if (next == m_states.begin())
    return {};
  auto a = std::prev(next)->second;
  // Two 30 Hz display intervals. Never extend a sensor's own lease.
  if (exposure - a.stamp > 67ms)
    return {};
  const auto first = a.stamp;
  a.stamp = exposure;
  if (!a.Valid())
    return {};
  if (next != m_states.end() && next->first - first <= 67ms)
  {
    const auto& b = next->second;
    const double u = double((exposure - first).count()) / (b.stamp - first).count();
    const auto mount = a.Panel().inv() * a.optical;
    const auto delta = cv::Affine3d(a.base.rotation().t() * b.base.rotation()).rvec();
    a.base = cv::Affine3d(a.base.rotation() * cv::Affine3d(delta * u).rotation(),
                          (1 - u) * a.base.translation() + u * b.base.translation());
    a.opening += (b.opening - a.opening) * u;
    a.optical = a.Panel() * mount;
  }
  return a;
}
} // namespace OASIS::TRAIN
