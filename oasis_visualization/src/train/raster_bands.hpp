/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "raster.hpp"

#include <array>
#include <vector>

namespace OASIS::TRAIN
{
// Convex screen faces in pixel centres and inverse metres. Horizontal bands
// share no samples. Append indices in submission order so strict comparisons
// keep the first material at equal depth, even across worker boundaries.
template<int MaxVertices>
class RasterBands
{
public:
  // Heights are in samples. Keep a pair of supersampled rows together.
  explicit RasterBands(cv::Size size, size_t reserve = 0)
    : m_size(size), m_bins((size.height + ROWS - 1) / ROWS)
  {
    m_faces.reserve(reserve);
  }

  void Add(const cv::Vec3f* points, int count, cv::Vec3b color = {})
  {
    CV_Assert(count >= 3 && count <= MaxVertices);
    float low = points[0][1], high = low;
    for (int i = 1; i < count; ++i)
    {
      low = std::min(low, points[i][1]);
      high = std::max(high, points[i][1]);
    }
    const int first = std::max(0, cvCeil(low));
    const int end = std::min(m_size.height, cvCeil(high));
    if (first >= end)
      return;
    // A tall clipped face can still miss every column. Evaluate each
    // ascending edge at both extremes of its interpolation parameter.
    // Reconstructing the end includes rounding from the subtract and add.
    if (end - first > ROWS)
    {
      float left = points[0][0], right = left;
      for (int i = 0, j = count - 1; i < count; j = i++)
      {
        const auto& a = points[points[j][1] < points[i][1] ? j : i];
        const auto& b = points[points[j][1] < points[i][1] ? i : j];
        const float last = a[0] + (b[0] - a[0]);
        left = std::min({left, a[0], last});
        right = std::max({right, a[0], last});
      }
      if (right <= 0 || left > m_size.width - 1)
        return;
    }
    const auto index = m_faces.size();
    auto& face = m_faces.emplace_back();
    std::copy_n(points, count, face.vertices.begin());
    face.count = count;
    face.color = color;
    face.first = first;
    face.end = end;
    for (int i = first / ROWS; i <= (end - 1) / ROWS; ++i)
      m_bins[i].push_back(index);
  }

  // Scan and resolve disjoint rows. Preserve existing depth for meshes
  // that accumulate into a shared buffer.
  // Output colours are defined only at samples with positive inverse depth.
  template<class Resolve>
  void Draw(cv::Mat& depth, cv::Mat* colors, Resolve resolve, bool clear = true) const
  {
    CV_DbgAssert(depth.type() == CV_32F && depth.size() == m_size);
    CV_DbgAssert(!colors || (colors->type() == CV_8UC3 && colors->size() == m_size));
    const auto draw = [&](const cv::Range& bands)
    {
      for (int i = bands.start; i < bands.end; ++i)
      {
        const int start = i * ROWS;
        const int end = std::min(start + ROWS, m_size.height);
        if (clear)
          depth.rowRange(start, end).setTo(0);
        for (auto index : m_bins[i])
        {
          const auto& f = m_faces[index];
          RasterRows(depth, f.vertices.data(), f.count, colors, f.color, std::max(start, f.first),
                     std::min(end, f.end));
        }
        resolve(cv::Range(start, end));
      }
    };
    // Budget at least 32 Ki samples per parallel stripe. Small meshes
    // cost less to scan directly than waking the pool.
    const int stripes = std::max(1, m_size.area() / 32768);
    cv::parallel_for_(cv::Range(0, static_cast<int>(m_bins.size())), draw, stripes);
  }

private:
  // At 1920 samples per row each 16-row depth band occupies 120 KiB
  static constexpr int ROWS = 16;
  struct Face
  {
    std::array<cv::Vec3f, MaxVertices> vertices;
    int count;
    cv::Vec3b color;
    int first;
    int end;
  };
  cv::Size m_size;
  std::vector<Face> m_faces;
  std::vector<std::vector<size_t>> m_bins;
};
} // namespace OASIS::TRAIN
