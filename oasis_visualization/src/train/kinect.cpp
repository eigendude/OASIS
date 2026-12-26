/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "kinect.hpp"

#include "raster.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>

namespace OASIS::TRAIN
{
namespace
{
using V = cv::Vec3d;
// IR optical center in RGB metres, 197714640447/calib_pose.yaml
const V IR(-.052459437807, .0000024496857, -.00026726163);
// The RGB lens is 30 mm in from the left end as seen from the front
const V HINGE(-.095, .023, -.030);

// Ease in over the first half metre of virtual optical depth. Begin at
// the 5 cm near plane to avoid projecting through the eye. The cubic has
// zero slope at both ends, including when the orbit reverses the approach.
double Visibility(double z)
{
  constexpr double near = .05;
  const double t = std::clamp((z - near) / (CameraGuide::RANGE - near), 0., 1.);
  return t * t * (3 - 2 * t);
}

cv::Vec3f Project(const cv::Matx33d& k, const V& point)
{
  const auto p = k * point;
  return cv::Vec3f(p[0] / p[2], p[1] / p[2], 1. / p[2]);
}

// Front glass in optical metres. Keep the luminous Xbox cutout readable
// at room scale, returning to a 12.6 mm diameter in close views.
V Glass(double x, double y, double metresPerPixel)
{
  const double radius = std::clamp(3.2 * metresPerPixel, .0063, .016);
  const double u = std::abs((x + .199) / radius), v = (y - .001) / radius;
  const double d = std::hypot(u, v);
  if (d < 1.)
  {
    // The two dark curved strokes meet just above the equator
    const double arc = -.22 + v * (-1.12 + .38 * v);
    const double half = .20 * (1. - v * v);
    return std::abs(u - std::abs(arc)) < half ? V(24, 22, 20) : V::all(255);
  }

  const double r = std::hypot(x, y);
  if (r < .015)
  {
    if (r > .0143 || std::abs(r - .009) < .0005)
      return {99, 94, 90};
    if (r > .009)
      return {51, 46, 45};
    if (std::hypot(x + .002, y + .003) < .0014)
      return {248, 226, 193};
    if (r < .003)
      return {18, 13, 11};
    return V(158, 99, 60) * (.4 - 60 * y);
  }
  if (std::hypot(x - IR[0], y - IR[1]) < .007)
    return {38, 19, 26};
  for (double led : {-.087, -.096, -.105})
    if (std::hypot(x - led, y) < .0017)
      return {20, 24, 210};
  const double reflection = std::clamp((-x - y - .133) * 9., 0., 1.);
  return V(21, 17, 15) + V(50, 46, 46) * reflection + V::all(110 * std::exp(-5 * (d - 1.)));
}

enum Part
{
  Bar,
  Pivot,
  Grille,
  Foot
};
struct Block
{
  Part part; // Which surface finish to use
  V center; // RGB frame for head, level hinge frame otherwise, metres
  V half; // Half-dimensions in metres
};
const Block BLOCKS[]{
    {Bar, {-.095, 0., -.030}, {.125, .020, .032}},
    {Pivot, {0., .001, 0.}, {.055, .009, .014}},
    {Grille, {0., .014, 0.}, {.125, .007, .031}},
    {Foot, {0., .022, 0.}, {.054, .0015, .027}},
};

V Shade(const Block& box, const V& hit, int axis, bool high, double scale)
{
  const V local = hit - box.center;
  // Fine silver chamfer along the perimeter of each visible panel
  for (int i = 0; i < 3; ++i)
    if (i != axis && box.half[i] - std::abs(local[i]) < std::clamp(.30 * scale, .0005, .0018))
      return {145, 132, 119};
  if (box.part == Bar && axis == 2 && high)
    return Glass(hit[0], hit[1], scale);
  if (box.part == Grille && axis == 2 && high)
  {
    // Staggered perforations, averaged below one pixel per hole
    const double row = local[1] / .001;
    const double col = local[0] / .001 + .5 * cvRound(row);
    if (scale < .0005 && std::hypot(col - std::round(col), row - std::round(row)) < .32)
      return V::all(8);
    return V(89, 83, 78) * (.74 + 38. * local[1]);
  }
  if (axis == 1 && !high)
  {
    if (box.part == Bar && std::abs(local[0]) < .11 && std::abs(local[2]) < .022 && scale < .001 &&
        std::abs(std::remainder(local[0], .0025)) < .00064)
      return {22, 20, 18};
    return {82, 75, 69};
  }
  return axis == 0 ? V(55, 47, 43) : V(30, 27, 26);
}
} // namespace

Kinect::Kinect(const cv::Affine3d& fromT0, const CameraGuide& rgb, std::optional<double> downward)
  : m_rgb(rgb)
{
  const auto home = fromT0.inv();
  const auto aim = home.rotation() * V(0, 0, 1);
  const V forward = cv::normalize(V(aim[0], aim[1], 0));
  const V right = forward.cross(V(0, 0, 1));
  const cv::Matx33d level(right[0], 0, forward[0], right[1], 0, forward[1], 0, -1, 0);
  const double pitch = std::atan2(-aim[2], std::hypot(aim[0], aim[1]));
  // Same five-degree mount agreement gate as the camera estimator
  if (!downward || !(std::abs(*downward - pitch) <= 5 * CV_PI / 180))
    downward = pitch;
  m_head = cv::Affine3d(level * cv::Affine3d(V(-*downward, 0, 0)).rotation(), home.translation());
  m_stand = cv::Affine3d(level, m_head * HINGE);
}

V Kinect::Infrared() const
{
  return m_head * IR;
}

cv::Rect Kinect::Bounds(cv::Size size, const cv::Affine3d& view, const Lens& lens) const
{
  cv::Rect result = m_rgb.Bounds(size, view * m_head, lens);
  for (const auto& box : BLOCKS)
  {
    const auto camera = view * (box.part == Bar ? m_head : m_stand);
    std::array<cv::Vec3f, 8> corners;
    for (int i = 0; i < 8; ++i)
    {
      V point = box.center;
      for (int j = 0; j < 3; ++j)
        point[j] += (i & (1 << j)) ? box.half[j] : -box.half[j];
      corners[i] = lens.k * (camera * point);
    }
    result |= ProjectedBounds(size, corners);
  }
  return result;
}

void Kinect::Draw(cv::Size size,
                  const cv::Affine3d& view,
                  const Lens& lens,
                  std::span<uint64_t> orbit,
                  const GuideOccluders& desks) const
{
  const cv::Affine3d frames[]{view * m_head, view * m_stand};
  // Fade the whole guide with the nearest point, including its curved cap
  const double fade = Visibility(m_rgb.NearestZ(frames[0]));
  m_rgb.Draw(size, view, m_head, lens, orbit, {255, 211, 79}, fade, desks);

  // Supersample just the projected fixture, usually about 40 by 12 px.
  // Keep a local face ID to shade the glass and grille in model space.
  constexpr int samples = 4;
  double visibility = 1.;
  std::array<std::array<cv::Vec3f, 8>, std::size(BLOCKS)> corners;
  cv::Rect bounds;
  for (const auto& box : BLOCKS)
    for (int i = 0; i < 8; ++i)
    {
      V point = box.center;
      for (int j = 0; j < 3; ++j)
        point[j] += (i & (1 << j)) ? box.half[j] : -box.half[j];
      const auto q = frames[box.part != Bar] * point;
      visibility = std::min(visibility, Visibility(q[2]));
      if (visibility == 0.)
        return;
      const auto p = Project(lens.k, q);
      corners[box.part][i] = p;
      bounds |= cv::Rect(cvFloor(p[0]) - 1, cvFloor(p[1]) - 1, 4, 4);
    }
  bounds &= cv::Rect({}, size);
  if (bounds.empty())
    return;

  const cv::Size tile(bounds.width * samples, bounds.height * samples);
  cv::Mat depth = cv::Mat::zeros(tile, CV_32F), faces(tile, CV_8UC3);
  for (const auto& box : BLOCKS)
  {
    auto& points = corners[box.part];
    for (auto& p : points)
    {
      p[0] = (p[0] - bounds.x + .5f) * samples - .5f;
      p[1] = (p[1] - bounds.y + .5f) * samples - .5f;
    }
    // Each bit selects the high or low coordinate of a box vertex
    for (int axis = 0; axis < 3; ++axis)
      for (int high = 0; high <= 1; ++high)
      {
        const int a = high << axis;
        const int b = 1 << ((axis + 1) % 3), c = 1 << ((axis + 2) % 3);
        const cv::Vec3f face[]{points[a], points[a | b], points[a | b | c], points[a | c]};
        RasterFace(depth, face, 4, &faces, cv::Vec3b(box.part, axis, high));
      }
  }

  const cv::Affine3d local[]{frames[0].inv(), frames[1].inv()};
  const auto rays = lens.k.inv();
  for (int y = 0; y < bounds.height; ++y)
    for (int x = 0; x < bounds.width; ++x)
    {
      auto& dst = orbit[(y + bounds.y) * size.width + x + bounds.x];
      float nearest = Depth(dst);
      V sum{};
      int count = 0;
      for (int j = 0; j < samples; ++j)
        for (int i = 0; i < samples; ++i)
        {
          const int u = x * samples + i, v = y * samples + j;
          const float z = depth.at<float>(v, u);
          if (z <= Depth(dst))
            continue;
          const auto face = faces.at<cv::Vec3b>(v, u);
          const V pixel(bounds.x + (u + .5) / samples - .5, bounds.y + (v + .5) / samples - .5, 1);
          const V hit = local[face[0] != Bar] * (rays * pixel / z);
          sum += Shade(BLOCKS[face[0]], hit, face[1], face[2], 1. / (z * lens.k(0, 0)));
          nearest = std::max(nearest, z);
          ++count;
        }
      if (count)
      {
        const int total = samples * samples;
        const auto color = (sum * visibility + Color(dst) * (total - count * visibility)) / total;
        dst = (uint64_t{std::bit_cast<uint32_t>(nearest)} << 32) | Pack(color);
      }
    }
}
} // namespace OASIS::TRAIN
