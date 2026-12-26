/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera_guide.hpp"

#include "raster.hpp"

namespace OASIS::TRAIN
{
namespace
{
using V = cv::Vec3d;

// The transparent viewing volume changes the tint only. Leave existing
// occluder depths and the boxcar surface bit available to later passes.
void Tint(uint64_t& pixel, double alpha, const V& color)
{
  pixel = (pixel & ~uint64_t{0xffffff}) | Pack(Color(pixel) * (1 - alpha) + color * alpha);
}

} // namespace

CameraGuide::CameraGuide(const cv::Affine3d& opticalInT0, cv::Size grid, const Lens& physical)
  : apex(opticalInT0.translation())
{
  // Half a metre of optical depth illustrates angular coverage
  constexpr double distance = .50;
  const auto rays = physical.k.inv();
  for (size_t i = 0; i < window.size(); ++i)
  {
    const V pixel(i == 1 || i == 2 ? grid.width - 1 : 0, i >= 2 ? grid.height - 1 : 0, 1);
    window[i] = opticalInT0 * (rays * pixel * distance);
  }
}

std::array<cv::Vec3f, 5> CameraGuide::Project(const cv::Affine3d& view, const Lens& lens) const
{
  std::array<cv::Vec3f, 5> p;
  for (size_t i = 0; i < p.size(); ++i)
    p[i] = lens.k * (view * (i == 4 ? apex : window[i]));
  return p;
}

void CameraGuide::Draw(cv::Size size,
                       const cv::Affine3d& view,
                       const Lens& lens,
                       std::span<uint64_t> pixels,
                       const V& bgr,
                       double visibility) const
{
  if (visibility <= 0.)
    return;
  auto p = Project(view, lens);
  const auto bounds = ProjectedBounds(size, p);
  if (bounds.empty())
    return;
  for (auto& q : p)
  {
    q[0] -= bounds.x * q[2];
    q[1] -= bounds.y * q[2];
  }
  // Only the nearest face tints a pixel, even at grazing angles
  cv::Mat faces = cv::Mat::zeros(bounds.size(), CV_32F);
  auto fill = [&](std::span<const cv::Vec3f> face)
  {
    cv::Vec3f projected[5];
    const int count = ClipNear(face, projected);
    if (count >= 3)
      RasterFace(faces, projected, count);
  };
  fill(std::span(p).first<4>());
  for (int i = 0; i < 4; ++i)
  {
    const cv::Vec3f side[]{p[i], p[(i + 1) % 4], p[4]};
    fill(side);
  }
  auto pixel = [&](int x, int y) -> uint64_t&
  { return pixels[(bounds.y + y) * size.width + bounds.x + x]; };
  // Low fill opacity keeps room detail legible through the volume
  auto blend = [&](const cv::Range& rows)
  {
    for (int y = rows.start; y < rows.end; ++y)
      for (int x = 0; x < bounds.width; ++x)
        if (faces.at<float>(y, x) > Depth(pixel(x, y)))
          Tint(pixel(x, y), .068 * visibility, bgr);
  };
  // Use at least 64 k output pixels per parallel stripe
  cv::parallel_for_(cv::Range(0, bounds.height), blend, std::max(1, bounds.area() / 65536));

  // A one-pixel antialiased stroke. Interpolate inverse optical Z along
  // the major screen axis to depth-test each sample against the room.
  auto edge = [&](cv::Vec3f a, cv::Vec3f b, double opacity)
  {
    // Clip only real edges. The cut through a face is not a guide ray.
    if (a[2] < NEAR_PLANE && b[2] < NEAR_PLANE)
      return;
    if (a[2] < NEAR_PLANE)
      a = AtNearPlane(a, b);
    if (b[2] < NEAR_PLANE)
      b = AtNearPlane(b, a);
    a = ProjectPixel(a);
    b = ProjectPixel(b);
    const bool steep = std::abs(b[1] - a[1]) > std::abs(b[0] - a[0]);
    if (steep)
    {
      std::swap(a[0], a[1]);
      std::swap(b[0], b[1]);
    }
    if (b[0] < a[0])
      std::swap(a, b);
    if (b[0] - a[0] < .5f)
      return;
    const auto step = (b - a) / (b[0] - a[0]);
    const int last = std::min(steep ? bounds.height : bounds.width, cvRound(b[0]) + 1);
    for (int u = std::max(0, cvRound(a[0])); u < last; ++u)
    {
      const auto q = a + step * (u - a[0]);
      for (int v = cvFloor(q[1]); v <= cvFloor(q[1]) + 1; ++v)
      {
        if (v < 0 || v >= (steep ? bounds.width : bounds.height))
          continue;
        auto& dst = steep ? pixel(v, u) : pixel(u, v);
        if (q[2] > Depth(dst))
          Tint(dst, visibility * opacity * (1. - std::abs(q[1] - v)), bgr);
      }
    }
  };
  for (int i = 0; i < 4; ++i)
  {
    edge(p[i], p[4], .64);
    edge(p[i], p[(i + 1) % 4], .92);
  }
}

} // namespace OASIS::TRAIN
