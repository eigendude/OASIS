/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <algorithm>
#include <bit>
#include <span>

#include <opencv2/core.hpp>

namespace OASIS::TRAIN
{
// Bit 24 identifies the orbit boxcar. Bit 25 protects live calibration
// marks and the car outline from guide tint until an opaque surface wins.
constexpr uint64_t KEEP_INK = uint64_t{1} << 25;

inline float Depth(uint64_t pixel)
{
  return std::bit_cast<float>(static_cast<uint32_t>(pixel >> 32));
}

inline cv::Vec3d Color(uint64_t pixel)
{
  return {double(pixel & 255), double((pixel >> 8) & 255), double((pixel >> 16) & 255)};
}

inline uint32_t Pack(cv::Vec3b bgr)
{
  return (bgr[2] << 16) | (bgr[1] << 8) | bgr[0];
}

// Rectified homogeneous pixels have optical Z in metres until division
constexpr float NEAR_PLANE = .05f;

inline cv::Vec3f ProjectPixel(const cv::Vec3f& p)
{
  const float inverse = 1.f / p[2];
  return {p[0] * inverse, p[1] * inverse, inverse};
}

inline cv::Vec3f AtNearPlane(const cv::Vec3f& a, const cv::Vec3f& b)
{
  const auto p = a + (b - a) * ((NEAR_PLANE - a[2]) / (b[2] - a[2]));
  return {p[0], p[1], NEAR_PLANE};
}

// Clip a convex face before perspective division. One additional vertex
// suffices when clipping against a single plane.
inline int ClipNear(std::span<const cv::Vec3f> face, cv::Vec3f* projected)
{
  int n = 0;
  auto previous = face.back();
  for (const auto& p : face)
  {
    if ((previous[2] < NEAR_PLANE) != (p[2] < NEAR_PLANE))
      projected[n++] = ProjectPixel(AtNearPlane(previous, p));
    if (p[2] >= NEAR_PLANE)
      projected[n++] = ProjectPixel(p);
    previous = p;
  }
  return n;
}

// Include near-plane intersections before bounding. All pairs include
// all convex hull edges even when the box straddles the eye. Clamp to
// the image before integer conversion and pad for stroke coverage.
inline cv::Rect ProjectedBounds(cv::Size size, std::span<const cv::Vec3f> points)
{
  cv::Rect bounds;
  auto include = [&](const cv::Vec3f& p)
  {
    const auto uv = ProjectPixel(p);
    const int x = cvFloor(std::clamp(uv[0], -6.f, float(size.width + 6)));
    const int y = cvFloor(std::clamp(uv[1], -6.f, float(size.height + 6)));
    bounds |= cv::Rect(x - 2, y - 2, 6, 6);
  };
  for (const auto& p : points)
    if (p[2] >= NEAR_PLANE)
    {
      include(p);
      for (const auto& q : points)
        if (q[2] < NEAR_PLANE)
          include(AtNearPlane(p, q));
    }
  return bounds & cv::Rect({}, size);
}

// Integer sample centres include the left boundary and exclude the right.
// Evaluate reciprocal Z from the left intersection, never by accumulation.
inline void RasterSpan(cv::Mat& depth,
                       cv::Mat* layer,
                       cv::Vec3b color,
                       int y,
                       const cv::Vec3f& left,
                       const cv::Vec3f& right)
{
  const int x0 = std::max(0, cvCeil(left[0]));
  const int x1 = std::min(depth.cols, cvCeil(right[0]));
  if (x0 >= x1)
    return;
  const float slope = (right[2] - left[2]) / (right[0] - left[0]);
  auto* nearest = depth.ptr<float>(y);
  auto* row = layer ? layer->ptr<cv::Vec3b>(y) : nullptr;
  for (int x = x0; x < x1; ++x)
  {
    const float inverse = left[2] + slope * (x - left[0]);
    if (inverse > nearest[x])
    {
      nearest[x] = inverse;
      if (row)
        row[x] = color;
    }
  }
}

// Only interpolate X and reciprocal Z. Splitting at the middle Y makes
// both active edges invariant for each run, even with a horizontal side.
inline void RasterTriangle(
    cv::Mat& depth, const cv::Vec3f* points, cv::Mat* layer, cv::Vec3b color, int first, int end)
{
  const auto* top = points;
  const auto* mid = points + 1;
  const auto* low = points + 2;
  if ((*top)[1] > (*mid)[1])
    std::swap(top, mid);
  if ((*mid)[1] > (*low)[1])
    std::swap(mid, low);
  if ((*top)[1] > (*mid)[1])
    std::swap(top, mid);
  auto scan = [&](int begin, int bottom, const cv::Vec3f& a, const cv::Vec3f& b)
  {
    const auto major = *low - *top, minor = b - a;
    for (int y = begin; y < bottom; ++y)
    {
      const auto u = *top + major * ((y - (*top)[1]) / major[1]);
      const auto v = a + minor * ((y - a[1]) / minor[1]);
      RasterSpan(depth, layer, color, y, u[0] < v[0] ? u : v, u[0] < v[0] ? v : u);
    }
  };
  const int split = std::clamp(cvCeil((*mid)[1]), first, end);
  scan(first, split, *top, *mid);
  scan(split, end, *mid, *low);
}

// Recompute intersections from the original endpoints in every band.
// Incremental stepping would change shared-edge rounding at pixel centres.
inline void RasterRows(cv::Mat& depth,
                       const cv::Vec3f* points,
                       int count,
                       cv::Mat* layer,
                       cv::Vec3b color,
                       int firstRow,
                       int bottom)
{
  if (count == 3 && firstRow < bottom)
  {
    RasterTriangle(depth, points, layer, color, firstRow, bottom);
    return;
  }
  for (int y = firstRow; y < bottom; ++y)
  {
    cv::Vec3f left{}, right{};
    bool first = true;
    for (int i = 0, j = count - 1; i < count; j = i++)
    {
      // Evaluate shared edges in the same direction for both triangles.
      // Opposite rounding at a pixel center can expose the underside.
      const bool ascending = points[j][1] < points[i][1];
      const auto& a = points[ascending ? j : i];
      const auto& b = points[ascending ? i : j];
      if (y < a[1] || y >= b[1])
        continue;
      const auto hit = a + (b - a) * ((y - a[1]) / (b[1] - a[1]));
      if (first || hit[0] < left[0])
        left = hit;
      if (first || hit[0] > right[0])
        right = hit;
      first = false;
    }
    RasterSpan(depth, layer, color, y, left, right);
  }
}

// Scan a convex face in pixel coordinates. Interpolating reciprocal
// depth across the projected edges keeps a shallow fixture in front of its
// wall even when the centre of the wall is closer than the fixture.
inline void RasterFace(cv::Mat& depth,
                       const cv::Vec3f* points,
                       int count,
                       cv::Mat* layer = nullptr,
                       cv::Vec3b color = {})
{
  float low = points[0][1], high = low;
  for (int i = 1; i < count; ++i)
  {
    low = std::min(low, points[i][1]);
    high = std::max(high, points[i][1]);
  }
  const int bottom = std::min(depth.rows, cvCeil(high));
  RasterRows(depth, points, count, layer, color, std::max(0, cvCeil(low)), bottom);
}
} // namespace OASIS::TRAIN
