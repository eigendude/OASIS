/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "render.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>

namespace OASIS::CONES
{
namespace
{
const cv::Scalar ORANGE(20, 112, 255), WHITE(245, 251, 255), DARK(30, 21, 14);
}

void Draw(cv::Mat& image,
          const cv::Affine3d& fromT0,
          const TRAIN::Lens& lens,
          std::span<const Fix> fixes)
{
  for (const auto& f : fixes)
  {
    const auto foot = fromT0 * f.position;
    const auto tip = fromT0 * (f.position + cv::Vec3d(0, 0, HEIGHT));
    if (!(foot[2] > .02 && tip[2] > .02))
      continue;
    const auto p = lens.Project(foot), q = lens.Project(tip);
    const double height = cv::norm(q - p);
    if (!(p.x >= 0 && p.x < image.cols && p.y >= 0 && p.y < image.rows && height < image.rows))
      continue;
    // Face the silhouette toward the eye. Retain the projected axis
    // and nominal 0.55 height base diameter even in a tilted view.
    const double width = std::clamp(.275 * lens.k(0, 0) * HEIGHT / foot[2], 2.5, 100.);
    const auto side =
        height > 1 ? cv::Point2d(p.y - q.y, q.x - p.x) * (width / height) : cv::Point2d(width, 0);
    const auto cross = [&](double h, double w) { return p + (q - p) * h + side * w; };
    std::vector<cv::Point> rim{p - side,      p + side,       cross(.05, .72),
                               cross(1, .16), cross(1, -.16), cross(.05, -.72)};
    cv::polylines(image, rim, true, DARK, 3, cv::LINE_AA);
    // A solid fill needs parallax. Leave conditionally placed cones open.
    if (f.views.size() > 1)
      cv::fillConvexPoly(image, rim, ORANGE, cv::LINE_AA);
    cv::polylines(image, rim, true, ORANGE, 1, cv::LINE_AA);
    for (double h : {.49, .82})
    {
      const auto w = .78 - .56 * h;
      cv::line(image, cross(h, -w), cross(h, w), WHITE, std::max(1, cvRound(height * .12)),
               cv::LINE_AA);
    }
  }
}

void Plan(cv::Mat& image, const TRAIN::Scene& scene, std::span<const Fix> fixes)
{
  if (fixes.empty() || image.cols < 640 || image.rows < 480)
    return;
  // Fit the 5.2 m railway envelope into the lower 64 px of Station.
  // Y increases toward the camera. Keep the printed grid unobstructed.
  const auto map = [&](cv::Vec3d p)
  { return cv::Point(cvRound(118 + 110 * p[0]), cvRound(image.rows - 64 + 72 * p[1])); };
  const cv::Rect bounds(10, image.rows - 75, 620, 70);
  auto panel = image(bounds);
  cv::addWeighted(panel, .32, cv::Mat(panel.size(), panel.type(), DARK), .68, 0, panel);
  std::vector<cv::Point> route;
  for (int i = 0; i < scene.JointCount(); ++i)
    route.push_back(map(scene.Joint(i).translation()));
  cv::polylines(image, route, true, cv::Scalar(155, 140, 120), 1, cv::LINE_AA);
  cv::putText(image, std::to_string(fixes.size()), {20, image.rows - 34}, cv::FONT_HERSHEY_DUPLEX,
              .62, ORANGE, 1, cv::LINE_AA);
  cv::putText(image, "T0", {22, image.rows - 15}, cv::FONT_HERSHEY_SIMPLEX, .36, WHITE, 1,
              cv::LINE_AA);
  for (const auto& f : fixes)
  {
    const auto p = map(f.position);
    if (bounds.contains(p))
      cv::circle(image, p, 2, f.views.size() > 1 ? WHITE : ORANGE,
                 f.views.size() > 1 ? cv::FILLED : 1, cv::LINE_AA);
  }
}
} // namespace OASIS::CONES
