/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera_guide.hpp"

#include "raster.hpp"

#include <opencv2/calib3d.hpp>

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

CameraGuide::CameraGuide(cv::Size grid, const cv::Matx33d& rectified)
  : m_grid(grid), m_rectified(rectified)
{
  // Rectified pinhole until the first native CameraInfo arrives
  SetDistortion(PlumbBob{});
}

bool CameraGuide::SetDistortion(const GuideDistortion& distortion)
{
  if (m_distortion == distortion)
    return true;

  // Interpolate pixel centres on either side of the principal point.
  // Keep every sample on its rectified ray, including the four corners.
  auto offset = [](int i, int count, double centre, int pixels)
  {
    const int mid = count / 2;
    return (i - mid) * (i < mid ? centre : pixels - 1 - centre) / mid;
  };
  std::vector<cv::Point2d> rays;
  rays.reserve(m_points.size());
  for (int row = 0; row < ROWS; ++row)
    for (int col = 0; col < COLS; ++col)
      rays.emplace_back(offset(col, COLS, m_rectified(0, 2), m_grid.width) / m_rectified(0, 0),
                        offset(row, ROWS, m_rectified(1, 2), m_grid.height) / m_rectified(1, 1));

  // Evaluate the native mapping in unit focal lengths. Raw pixels and the
  // rectified image have different focal lengths, particularly on Falcon.
  std::vector<cv::Point2d> mapped;
  if (const auto* fish = std::get_if<Equidistant>(&distortion))
    cv::fisheye::distortPoints(rays, mapped, cv::Matx33d::eye(), *fish);
  else
  {
    const Lens native{cv::Matx33d::eye(), std::get<PlumbBob>(distortion)};
    mapped.reserve(rays.size());
    for (const auto& p : rays)
      mapped.push_back(native.Project({p.x, p.y, 1.}));
  }

  // A lens map specifies angle, not distance. Choose the Z whose transverse
  // coordinates best fit the native projection while preserving direction.
  // This is radial magnification, with a unit limit at the optical axis.
  decltype(m_points) points;
  double farthest = 0.;
  for (size_t i = 0; i < rays.size(); ++i)
  {
    const auto& p = rays[i];
    const double rr = p.dot(p);
    const double scale = rr > 0 ? p.dot(mapped[i]) / rr : 1.;
    const double z = RANGE * scale;
    if (!(z > 0.) || !std::isfinite(z))
      return false;
    points[i] = V(p.x, p.y, 1.) * z;
    farthest = std::max(farthest, z);
  }
  m_points = points;
  m_distortion = distortion;
  m_bounds = {};
  int i = 0;
  for (int row : {0, ROWS - 1})
    for (int col : {0, COLS - 1})
    {
      const auto& p = Point(col, row);
      m_bounds[i++] = p * (farthest / p[2]);
    }
  return true;
}

double CameraGuide::NearestZ(const cv::Affine3d& camera) const
{
  double z = camera.translation()[2];
  for (const auto& p : m_points)
    z = std::min(z, (camera * p)[2]);
  return z;
}

cv::Rect CameraGuide::Bounds(cv::Size size, const cv::Affine3d& camera, const Lens& lens) const
{
  std::array<cv::Vec3f, 5> box;
  for (size_t i = 0; i < box.size(); ++i)
    box[i] = lens.k * (camera * m_bounds[i]);
  return ProjectedBounds(size, box);
}

void CameraGuide::Draw(cv::Size size,
                       const cv::Affine3d& camera,
                       const Lens& lens,
                       std::span<uint64_t> pixels,
                       const V& bgr,
                       double visibility) const
{
  if (visibility <= 0.)
    return;
  const auto bounds = Bounds(size, camera, lens);
  if (bounds.empty())
    return;
  auto k = lens.k;
  k(0, 2) -= bounds.x;
  k(1, 2) -= bounds.y;
  const auto rotation = k * camera.rotation();
  const auto apex = k * camera.translation();
  std::array<cv::Vec3f, ROWS * COLS> p;
  for (size_t i = 0; i < p.size(); ++i)
    p[i] = rotation * m_points[i] + apex;

  // Only the nearest face tints a pixel, even at grazing angles
  cv::Mat faces = cv::Mat::zeros(bounds.size(), CV_32F);
  auto fill = [&](cv::Vec3f a, cv::Vec3f b, cv::Vec3f c)
  {
    const cv::Vec3f triangle[]{a, b, c};
    cv::Vec3f projected[4];
    const int count = ClipNear(triangle, projected);
    if (count >= 3)
      RasterFace(faces, projected, count);
  };
  for (int row = 0; row < ROWS - 1; ++row)
    for (int col = 0; col < COLS - 1; ++col)
    {
      const int i = row * COLS + col;
      fill(p[i], p[i + 1], p[i + COLS]);
      fill(p[i + 1], p[i + COLS + 1], p[i + COLS]);
    }

  // Close each planar side against the exact same rim as the cap.
  // Stroke only the perimeter and the four original corner rays.
  auto rim = [&](auto segment)
  {
    for (int row : {0, ROWS - 1})
      for (int col = 0; col < COLS - 1; ++col)
      {
        const int i = row * COLS + col;
        segment(p[i], p[i + 1]);
      }
    for (int col : {0, COLS - 1})
      for (int row = 0; row < ROWS - 1; ++row)
      {
        const int i = row * COLS + col;
        segment(p[i], p[i + COLS]);
      }
  };
  rim([&](auto a, auto b) { fill(a, b, apex); });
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
  for (int row : {0, ROWS - 1})
    for (int col : {0, COLS - 1})
      edge(p[row * COLS + col], apex, .64);
  rim([&](auto a, auto b) { edge(a, b, .92); });
}

} // namespace OASIS::TRAIN
