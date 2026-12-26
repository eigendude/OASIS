/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "cones.hpp"

#include <cmath>

#include <opencv2/imgproc.hpp>

namespace OASIS::CONES
{
// Visit the projected miniature footprint at native sensor resolution.
// Both detectors use the same T0 support, scale and safe sample bounds.
template<typename Visitor>
void Scan(const cv::Mat& bgr, const Exposure& s, std::span<const cv::Affine3d> desks, Visitor visit)
{
  const cv::Matx33d rays = s.pose.rotation() * s.k.inv();
  const auto eye = s.pose.translation();
  const auto camera = s.pose.inv();
  const auto up = camera.rotation() * cv::Vec3d(0, 0, HEIGHT);
  for (const auto& desk : desks)
  {
    // Measured Fredrik half spans plus 45 mm to retain edge detections
    // under grazing-angle registration error. T0 defines level Z=0.
    constexpr double X = 1.38430 / 2 + .045, Y = .720725 / 2 + .045;
    const auto local = desk.inv();
    std::vector<cv::Point2f> corners;
    for (double a : {-X, X})
      for (double b : {-Y, Y})
      {
        auto p = s.k * (camera * (desk * cv::Vec3d(a, b, 0)));
        if (p[2] > .1)
          corners.emplace_back(p[0] / p[2], p[1] / p[2]);
      }
    if (corners.empty())
      continue;
    auto bounds = cv::Rect(0, 0, bgr.cols, bgr.rows);
    if (corners.size() == 4)
      bounds &= cv::boundingRect(corners);
    for (int y = bounds.y; y < bounds.br().y; ++y)
    {
      auto ray = rays * cv::Vec3d(bounds.x, y, 1);
      const auto step = rays * cv::Vec3d(1, 0, 0);
      for (int x = bounds.x; x < bounds.br().x; ++x, ray += step)
      {
        if (ray[2] >= 0)
          continue;
        const double depth = -eye[2] / ray[2];
        const double h = ((y - s.k(1, 2)) * up[2] - s.k(1, 1) * up[1]) / (depth + up[2]);
        // Below nine pixels the two white bands merge. Above 80 px
        // these miniature templates no longer model the resolved base.
        if (!(h >= 9 && h <= 80 && y > 1.2 * h))
          continue;
        const auto base = local * (eye + depth * ray);
        if (std::abs(base[0]) > X || std::abs(base[1]) > Y)
          continue;
        const double lean = (s.k(0, 0) * up[0] - (x - s.k(0, 2)) * up[2]) / (depth + up[2]);
        const double margin = .4 * h + 1.2 * std::abs(lean) + 2;
        if (!(x >= margin && x + margin < bgr.cols))
          continue;
        visit(x, y, h, lean);
      }
    }
  }
}
} // namespace OASIS::CONES
