/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "scene.hpp"
#include "tv.hpp"

#include <algorithm>

#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
// Per exposure only. Count the canonical family and ID before any
// quality filtering. A bad second decode still makes the key ambiguous.
class References
{
public:
  template<typename Rows>
  References(const Scene& scene, const Rows& rows) : m_counts(scene.prints.size())
  {
    for (const auto& d : rows)
      if (const auto slot = scene.Find(d.family, d.id))
        ++m_counts[*slot];
    for (const auto& d : rows)
      if (const auto slot = scene.Find(d.family, d.id))
      {
        if (Duplicate(*slot) || !scene.prints[*slot].television || d.hamming < 0 || d.hamming > 2)
          continue;
        // Exclusion only. Map the observed TV sheet to its local plane
        // using the measured ink offsets. Never use it for world pose.
        const auto ink = TvTagCorners(cv::Affine3d::Identity());
        std::vector<cv::Point2f> pixels, plane;
        for (size_t i = 0; i < 4; ++i)
        {
          pixels.emplace_back(d.corners[i].x, d.corners[i].y);
          plane.emplace_back(ink[i][0], ink[i][1]);
        }
        if (cv::checkRange(pixels) && cv::isContourConvex(pixels))
          m_screens.emplace_back(cv::getPerspectiveTransform(pixels, plane));
      }
  }

  bool Duplicate(size_t slot) const { return m_counts.at(slot) > 1; }
  template<typename Tag>
  bool Screen(const Tag& d) const
  {
    for (const auto& h : m_screens)
      for (const auto& c : d.corners)
      {
        const auto p = h * cv::Vec3d(c.x, c.y, 1);
        if (std::abs(p[0]) <= std::abs(p[2]) * TV_WIDTH / 2 &&
            std::abs(p[1]) <= std::abs(p[2]) * TV_HEIGHT / 2)
          return true;
      }
    return false;
  }

private:
  std::vector<size_t> m_counts;
  std::vector<cv::Matx33d> m_screens;
};
} // namespace OASIS::TRAIN
