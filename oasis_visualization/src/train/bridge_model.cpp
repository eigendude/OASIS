/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "bridges.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace OASIS::TRAIN
{
namespace
{
using V = cv::Vec3f;
const V X{1, 0, 0}, Y{0, 1, 0}, Z{0, 0, 1};

// Model dimensions in millimetres, converted to metres at the mesh boundary
constexpr float PITCH = 8.f, HEIGHT = 9.6f;
constexpr float BORE = 2.4f, BORE_HEIGHT = 5.6f;
constexpr float STUD = 2.4f, INSIDE = 1.6f, RISE = 1.8f;

// Keep the same silhouette at a distance. Resolve the holes and hollow
// studs only once a pin opening covers more than a pixel.
class Builder
{
public:
  explicit Builder(int sides)
  {
    for (int i = 0; i < sides; ++i)
    {
      // Put a vertex on each diagonal so the outer cell reaches all corners
      const float theta = CV_PI / 4 + i * (2 * CV_PI / sides);
      m_circle.emplace_back(std::cos(theta), std::sin(theta));
    }
  }

  // Origin at the bottom center of the starting end. The two unit
  // directions allow the same brick to stand upright with sideways studs.
  void Brick(V origin, V along, V up, int count, bool studs, float extension = 0)
  {
    const V across = up.cross(along);
    const V half = across * (PITCH / 2);
    const V h = up * HEIGHT;
    const V end = origin + along * (PITCH * count + extension);
    Face(origin - half, end - half, end + half, origin + half, h);
    Face(origin + half, end + half, end - half, origin - half);
    Face(origin - half, origin - half + h, origin + half + h, origin + half);
    Face(end + half, end + half + h, end - half + h, end - half);

    // The first and last half stud have no pin hole
    auto solid = [&](V a, V b)
    {
      Face(a, b, b + h, a + h, -half);
      Face(b, a, a + h, b + h, half);
    };
    if (m_circle.empty())
    {
      solid(origin, end);
      return;
    }
    solid(origin, origin + along * (PITCH / 2));
    solid(end - along * (PITCH / 2 + extension), end);

    // Join each rectangular cell to a circular through bore on
    // each side. No face covers the aperture.
    for (int i = 1; i < count; ++i)
    {
      const V at = origin + along * (PITCH * i);
      const auto cell = [&](cv::Vec2f p)
      {
        // Divide directly so the dominant component lands exactly on ±1.
        // Vec division multiplies by a rounded reciprocal, which can put
        // the guard below the desk plane when the multiply and add fuse.
        const float scale = std::max(std::abs(p[0]), std::abs(p[1]));
        p = {p[0] / scale, p[1] / scale};
        return at + along * (p[0] * PITCH / 2) + h * ((1 + p[1]) / 2);
      };
      const auto hole = [&](cv::Vec2f p)
      { return at + up * BORE_HEIGHT + (along * p[0] + up * p[1]) * BORE; };
      auto a = cell(m_circle.back()), b = hole(m_circle.back());
      for (auto p : m_circle)
      {
        const auto c = cell(p), d = hole(p);
        // Bevel each opening only when the rim resolves on screen
        if (m_circle.size() > 8)
        {
          const V center = at + up * BORE_HEIGHT;
          const V e = center + (b - center) * 1.2f, f = center + (d - center) * 1.2f;
          const V inset = half * .9f;
          Face(a, c, f, e, -half);
          Face(c, a, e, f, half);
          Face(e - half, f - half, d - inset, b - inset, {}, .93f);
          Face(f + half, e + half, b + inset, d + inset, {}, .93f);
          Face(b - inset, d - inset, d + inset, b + inset, {}, .55f);
        }
        else
        {
          Face(a, c, d, b, -half);
          Face(c, a, b, d, half);
          Face(b - half, d - half, d + half, b + half, {}, .55f);
        }
        a = c;
        b = d;
      }
    }
    if (!studs)
      return;
    for (int i = 0; i < count; ++i)
    {
      const V center = origin + along * ((i + .5f) * PITCH) + h;
      const auto radial = [&](cv::Vec2f p) { return along * p[0] + across * p[1]; };
      const V rise = up * RISE;
      V prev = radial(m_circle.back());
      for (auto p : m_circle)
      {
        const V next = radial(p);
        const V a = center + prev * STUD, b = center + next * STUD;
        const V c = center + prev * INSIDE, d = center + next * INSIDE;
        Face(a, b, b + rise, a + rise);
        Face(a, b, d, c, rise, 1.12f);
        Face(d, c, c + rise, d + rise, {}, .65f);
        prev = next;
      }
    }
  }

  std::vector<BridgeFace> faces;

private:
  void Face(V a, V b, V c, V d, V shift = {}, float light = 1.f)
  {
    // Fixed overhead fill and a soft side light. Shade cavities in amber.
    const V normal = cv::normalize((b - a).cross(d - a));
    const float gain = light * (.88f + .12f * normal[2] + .1f * normal[0]);
    const cv::Vec3b color = V(31, 233, 292) * gain;
    faces.push_back(
        {{(a + shift) * .001f, (b + shift) * .001f, (c + shift) * .001f, (d + shift) * .001f},
         color});
  }

  std::vector<cv::Vec2f> m_circle;
};

std::vector<BridgeFace> Build(int sides, bool front)
{
  Builder model(sides);
  for (float side : {-1.f, 1.f})
  {
    // Two 2-by-50 stringers leave four studs of air between them.
    // Stagger the brick ends across both courses and the paired rows.
    for (int row : {0, 1})
      for (int layer : {0, 1})
      {
        const bool reverse = row != layer;
        float x = -25;
        for (int length : reverse ? std::array{10, 16, 16, 8} : std::array{8, 10, 16, 16})
        {
          // Front junctions leave 7.6 mm more room for the middle desk.
          // Split this between the two plain end margins without moving
          // any studs or hole centers.
          const float extension = front && x + length == 25 ? PITCH / 2 : 0;
          model.Brick({x * PITCH, side * (2.5f + row) * PITCH, (layer - 2) * HEIGHT}, X, Z, length,
                      layer == 1, extension);
          x += length;
        }
      }
    for (float end : {-1.f, 1.f})
    {
      // The raised outside cheek laps eight studs onto the desk. The
      // inner row stops at the edge to make room for the upright bricks.
      for (int layer : {0, 1})
      {
        model.Brick({end * 17 * PITCH, side * 5.5f * PITCH, layer * HEIGHT}, end * X, Z, 16,
                    layer == 1);
        model.Brick({end * 25 * PITCH, side * 4.5f * PITCH, layer * HEIGHT}, end * X, Z, 8,
                    layer == 1);
      }
      // Six sideways 1x6 bricks. Align the second hole from the top
      // with the bottom row of holes in the raised cheek.
      for (int i = 0; i < 6; ++i)
        model.Brick(
            {end * (21 * PITCH + (i - 3) * HEIGHT), side * 4.5f * PITCH, BORE_HEIGHT - 4 * PITCH},
            Z, end * X, 6, i == 5);
    }
  }
  // One transverse support under each end, two adjacent 1x8 beams.
  // Their full length is the eight-stud tie width, inside the cheeks.
  for (float end : {-1.f, 1.f})
    for (float x : {23.5f, 24.5f})
      model.Brick({end * x * PITCH, -4 * PITCH, -3 * HEIGHT}, Y, Z, 8, true);
  return std::move(model.faces);
}
} // namespace

const std::vector<BridgeFace>& GirderModel(bool front, double pixelsPerStud)
{
  // A pin bore spans 60% of the pitch. Skip subpixel bores and use
  // octagons until they exceed four pixels in diameter.
  if (pixelsPerStud < 2)
  {
    static const std::array small{Build(0, false), Build(0, true)};
    return small[front];
  }
  if (pixelsPerStud < 7)
  {
    static const std::array medium{Build(8, false), Build(8, true)};
    return medium[front];
  }
  static const std::array large{Build(16, false), Build(16, true)};
  return large[front];
}
} // namespace OASIS::TRAIN
