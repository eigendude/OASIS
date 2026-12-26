/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "region.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/calib3d.hpp>

namespace OASIS::LOCALIZATION
{
namespace
{
using Gradient = cv::Matx<double, 2, 3>;

auto Derivative(const Gradient& g, const cv::Vec3d& d)
{
  cv::Matx<double, 2, 6> h;
  const auto rotation = g * cv::Matx33d(0, -d[2], d[1], d[2], 0, -d[0], -d[1], d[0], 0);
  for (int i = 0; i < 2; ++i)
    for (int j = 0; j < 3; ++j)
    {
      h(i, j) = -g(i, j);
      h(i, j + 3) = rotation(i, j);
    }
  return h;
}

double Scale(const cv::Matx22d& variance)
{
  // Largest principal standard deviation of a 2D ellipse
  return std::sqrt(
      .5 * (cv::trace(variance) + std::hypot(variance(0, 0) - variance(1, 1), 2 * variance(0, 1))));
}
} // namespace

std::optional<Region> ProjectRegion(const Estimate& camera,
                                    const Print& print,
                                    const cv::Matx33d& k,
                                    const std::vector<double>& distortion,
                                    bool movable)
{
  const auto view = camera.pose.inv();
  if (print.xyz.size() != 4)
    return {};
  for (const auto& p : print.xyz)
    if (!((view * cv::Vec3d(p))[2] > 0))
      return {};
  std::vector<cv::Point2d> uv;
  cv::Mat jac;
  cv::projectPoints(print.xyz, view.rvec(), view.translation(), k, distortion, uv, jac);
  double sigma = 0, growth = 0;
  cv::Point2d lo = uv.front(), hi = lo;
  for (int i = 0; i < 4; ++i)
  {
    // OpenCV columns 3..5 differentiate optical translation, including
    // distortion. Columns 6..9 differentiate the four lens parameters.
    const Gradient g = Gradient(jac(cv::Rect(3, 2 * i, 3, 2))) * view.rotation();
    const auto lens = cv::Matx<double, 2, 4>(jac(cv::Rect(6, 2 * i, 4, 2)));
    const cv::Vec3d x(print.xyz[i]);
    const auto h = Derivative(g, x - camera.pose.translation());
    const auto a = Derivative(g, x - print.landmark.pose.translation());
    // The signs of the cross terms are unknown after marginalization.
    // Sum directional scales, including the shared half-pixel lens mode.
    const double bound = Scale(h * camera.covariance * h.t()) +
                         Scale(a * print.landmark.covariance * a.t()) + .5 * Scale(lens * lens.t());
    if (!std::isfinite(bound))
      return {};
    sigma = std::max(sigma, bound);
    const auto turn = h.get_minor<2, 3>(0, 3);
    const double speed =
        (movable ? .5 : .1) * Scale(g * g.t()) + (movable ? 1. : .2) * Scale(turn * turn.t());
    growth = std::max(growth, speed);
    lo.x = std::min(lo.x, uv[i].x);
    lo.y = std::min(lo.y, uv[i].y);
    hi.x = std::max(hi.x, uv[i].x);
    hi.y = std::max(hi.y, uv[i].y);
  }
  // Three projected scales plus the independent half-pixel corner floor.
  // Avoid integer overflow for rays approaching the optical horizon.
  const double margin = 3 * (sigma + .5);
  if (!(cv::norm(lo) + cv::norm(hi) + margin < 1e8 && std::isfinite(growth)))
    return {};
  return Region{cv::Rect(cv::Point(cvFloor(lo.x - margin), cvFloor(lo.y - margin)),
                         cv::Point(cvCeil(hi.x + margin) + 1, cvCeil(hi.y + margin) + 1)),
                sigma, growth};
}
} // namespace OASIS::LOCALIZATION
