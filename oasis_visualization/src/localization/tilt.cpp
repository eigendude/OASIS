/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "tilt.hpp"

#include <cmath>

namespace OASIS::LOCALIZATION
{
namespace
{
// For fixed-axis dR, df = dR cross f. Differentiate -asin(f.z)
// about the horizontal right axis perpendicular to optical forward.
Vector Derivative(const cv::Matx33d& rotation)
{
  const double x = rotation(0, 2), y = rotation(1, 2);
  const double length = std::hypot(x, y);
  return {0., 0., 0., -y / length, x / length, 0.};
}

} // namespace

std::optional<Tilt> Inclination(const cv::Vec3d& a, const cv::Matx33d& cov)
{
  const double g = cv::norm(a), horizontal = std::hypot(a[0], a[1]);
  // A 10% magnitude gate rejects gross motion. Stay away from the
  // vertical singularity and require a positive definite covariance.
  if (!(g > .9 * 9.80665 && g < 1.1 * 9.80665 && horizontal > .1 * g && a[1] < 0) ||
      !cv::checkRange(cov) || cv::norm(cov - cov.t()) > 1e-8 ||
      !(cov(0, 0) > 0 && cov(0, 0) * cov(1, 1) > cov(0, 1) * cov(0, 1) && cv::determinant(cov) > 0))
    return {};
  // Jacobian of atan2(-az, hypot(ax, ay)), in rad per m/s²
  const cv::Vec3d j =
      cv::Vec3d(a[0] * a[2] / horizontal, a[1] * a[2] / horizontal, -horizontal) / (g * g);
  return Tilt{std::atan2(-a[2], horizontal), j.dot(cov * j)};
}

std::optional<Tilt> CameraTilt(const Estimate& camera)
{
  const auto r = camera.pose.rotation();
  const double level = std::hypot(r(0, 2), r(1, 2));
  if (!(level > .1))
    return {};
  const auto h = Derivative(r);
  return Tilt{std::atan2(-r(2, 2), level), h.dot(camera.covariance * h)};
}

void TiltHistory::Add(int64_t ns, const cv::Vec3d& up, const cv::Matx33d& covariance, Tilt mount)
{
  if (ns <= 0 || (!m_samples.empty() && ns <= m_samples.back().ns))
    return;
  const auto tilt = Inclination(up, covariance);
  Tilt angle{0., -1.};
  if (tilt && mount.variance >= 0)
    angle = {tilt->radians + mount.radians, tilt->variance + mount.variance};
  m_samples.push_back({ns, angle});
  // Falcon exposures arrive hundreds of milliseconds after gravity.
  // Bound by two seconds and 256 reports even if a clock stalls.
  while (m_samples.size() > 256 || ns - m_samples.front().ns > 2'000'000'000)
    m_samples.pop_front();
}

std::optional<TiltHistory::Sample> TiltHistory::At(int64_t exposureNs) const
{
  for (auto it = m_samples.rbegin(); it != m_samples.rend(); ++it)
    if (it->ns <= exposureNs)
    {
      // At most two 10 Hz Kinect periods, never a future reading
      if (exposureNs - it->ns <= 200'000'000 && it->angle.variance > 0)
        return *it;
      break;
    }
  return {};
}

bool FuseTilt(Estimate& camera,
              Tilt gravity,
              const std::vector<Print>& prints,
              const cv::Matx33d& k,
              double tolerance)
{
  const auto visual = CameraTilt(camera);
  if (!visual || !(visual->variance > 0 && gravity.variance > 0))
    return false;
  const double innovation = gravity.radians - visual->radians;
  const double variance = visual->variance + gravity.variance;
  // Reject three-sigma conflicts and a changed mount (>5 degrees)
  if (!(std::isfinite(variance) && std::abs(innovation) <= 5 * CV_PI / 180 &&
        innovation * innovation <= 9 * variance))
    return false;
  // Scalar Kalman correction in the existing six fixed axes. Keep the
  // translation/rotation cross terms so the optical rays stay registered.
  const auto h = Derivative(camera.pose.rotation());
  const auto gain = (camera.covariance * h) / variance;
  const auto dx = gain * innovation;
  const cv::Affine3d delta(cv::Vec3d(dx[3], dx[4], dx[5]));
  const cv::Affine3d updated(delta.rotation() * camera.pose.rotation(),
                             camera.pose.translation() + cv::Vec3d(dx[0], dx[1], dx[2]));
  const auto before = camera.pose.inv(), after = updated.inv();
  for (const auto& print : prints)
    for (size_t i = 0; i < print.xyz.size(); ++i)
    {
      auto error = [&](const cv::Affine3d& view)
      {
        const auto p = k * (view * cv::Vec3d(print.xyz[i]));
        if (!(p[2] > 0))
          return INFINITY;
        return static_cast<float>(cv::norm(cv::Point2d(p[0] / p[2], p[1] / p[2]) - print.uv[i]));
      };
      if (error(before) <= tolerance && !(error(after) <= tolerance))
        return false;
    }
  camera.pose = updated;
  const auto residual = Cov::eye() - gain * h.t();
  for (auto& mode : camera.shared)
    mode = residual * mode;
  camera.covariance =
      residual * camera.covariance * residual.t() + (gain * gain.t()) * gravity.variance;
  return true;
}
} // namespace OASIS::LOCALIZATION
