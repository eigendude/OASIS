/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "guide_shadows.hpp"

#include <algorithm>
#include <limits>

namespace OASIS::TRAIN
{
namespace
{
using V = cv::Vec3d;
using Patch = GuideShadows::Patch;

// Dimensionless roundoff allowance for a point already on a mesh face
constexpr double ON_FACE = 1.e-10;

bool Outside(std::span<const V> points, const std::array<V, 4>& planes)
{
  if (std::ranges::none_of(points, [&](const V& p) { return planes[3].dot(p) > 1. + ON_FACE; }))
    return true;
  for (int i = 0; i < 3; ++i)
    if (std::ranges::none_of(points, [&](const V& p) { return planes[i].dot(p) >= 0.; }))
      return true;
  return false;
}

// Split a convex patch in optical metres. A two-point rim is an open
// segment, so it has no closing edge.
void Split(Patch& inside, const V& normal, double offset, std::vector<Patch>& output)
{
  if (std::ranges::none_of(inside, [&](const V& p) { return normal.dot(p) < offset; }))
    return;
  Patch keep, outside;
  auto last = inside.size() == 2 ? inside.front() : inside.back();
  double a = normal.dot(last) - offset;
  for (const auto& p : inside)
  {
    const double b = normal.dot(p) - offset;
    if ((a < 0 && b > 0) || (a > 0 && b < 0))
    {
      const auto hit = last + (p - last) * (a / (a - b));
      keep.push_back(hit);
      outside.push_back(hit);
    }
    if (b >= 0)
      keep.push_back(p);
    if (b <= 0)
      outside.push_back(p);
    last = p;
    a = b;
  }
  const size_t minimum = inside.size() == 2 ? 2 : 3;
  if (outside.size() >= minimum)
    output.push_back(std::move(outside));
  if (keep.size() < minimum)
    keep.clear();
  inside = std::move(keep);
}
} // namespace

GuideShadows::GuideShadows(const GuideOccluders& desks,
                           const cv::Affine3d& optical,
                           std::span<const V> bounds)
{
  if (!desks.mesh)
    return;
  // Cull in optical space before constructing shadows. A face beyond
  // the guide can still have an infinite plane through the guide.
  V low{}, high{};
  for (const auto& p : bounds)
    for (int i = 0; i < 3; ++i)
    {
      low[i] = std::min(low[i], p[i]);
      high[i] = std::max(high[i], p[i]);
    }
  auto outside = [&](const V& a, const V& b, const V& c)
  {
    for (int i = 0; i < 3; ++i)
      if (std::min({a[i], b[i], c[i]}) > high[i] || std::max({a[i], b[i], c[i]}) < low[i])
        return true;
    return false;
  };
  const auto vertices = desks.mesh->Vertices();
  const auto fromT0 = optical.inv();
  std::vector<V> points(vertices.size());
  for (const auto& pose : desks.poses)
  {
    const auto transform = fromT0 * pose;
    for (size_t i = 0; i < points.size(); ++i)
      points[i] = transform * vertices[i];
    for (const auto& f : desks.mesh->Triangles())
    {
      const auto& a = points[f[0]];
      const auto& b = points[f[1]];
      const auto& c = points[f[2]];
      if (outside(a, b, c))
        continue;
      const auto bc = b.cross(c);
      const double det = a.dot(bc);
      // An edge-on triangle subtends zero solid angle at the emitter
      if (std::abs(det) <= std::numeric_limits<double>::epsilon() * cv::norm(a) * cv::norm(bc))
        continue;
      Shadow shadow{{bc / det, c.cross(a) / det, a.cross(b) / det, (b - a).cross(c - a) / det},
                    std::abs(det)};
      if (!Outside(bounds, shadow.planes))
        m_shadows.push_back(shadow);
    }
  }
  // Process broad faces before details behind them to avoid subdividing
  // the cap for invisible supports. The determinant is six times the
  // volume swept out by the triangle and the optical centre.
  std::ranges::sort(m_shadows, std::greater{}, &Shadow::volume);
}

std::vector<Patch> GuideShadows::Cut(std::span<const V> patch) const
{
  std::vector<Patch> pieces;
  for (const auto& shadow : m_shadows)
  {
    const auto& planes = shadow.planes;
    if (Outside(patch, planes))
      continue;
    if (pieces.empty())
      pieces.emplace_back(patch.begin(), patch.end());
    // Keep outside pieces at their previous range. Only shorten the inside
    // part, so overlapping instances resolve to the first hit in any order.
    const size_t count = pieces.size();
    for (size_t i = 0; i < count; ++i)
    {
      if (Outside(pieces[i], planes))
        continue;
      auto inside = pieces[i];
      const auto start = pieces.size();
      for (int j : {3, 0, 1, 2})
      {
        Split(inside, planes[j], j == 3 ? 1. : 0., pieces);
        if (inside.empty())
          break;
      }
      if (inside.empty())
      {
        pieces.resize(start);
        continue;
      }
      for (auto& p : inside)
        p /= planes[3].dot(p);
      pieces[i] = std::move(inside);
    }
  }
  return pieces;
}

V GuideShadows::Endpoint(const V& point) const
{
  double scale = 1.;
  for (const auto& shadow : m_shadows)
  {
    const auto& planes = shadow.planes;
    if (planes[0].dot(point) >= -ON_FACE && planes[1].dot(point) >= -ON_FACE &&
        planes[2].dot(point) >= -ON_FACE)
      scale = std::max(scale, planes[3].dot(point));
  }
  return scale > 1. + ON_FACE ? point / scale : point;
}
} // namespace OASIS::TRAIN
