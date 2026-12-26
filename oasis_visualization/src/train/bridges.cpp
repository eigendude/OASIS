/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "bridges.hpp"

#include "raster.hpp"

#include <algorithm>
#include <bit>

namespace OASIS::TRAIN
{
namespace
{
// Optical near plane in metres, shared with the desk and car
constexpr float NEAR_Z = .05f;

// Conservative extents in metres. Include both 8-stud overhangs, both
// outer cheeks and the bottom of the third course below the track.
cv::Rect Bounds(const cv::Affine3d& camera, const Lens& lens, cv::Size size)
{
  cv::Rect bounds;
  const cv::Rect frame({}, size);
  // A sphere of radius 270 mm encloses the 264 x 48 x 29 mm half-box
  if (camera.translation()[2] < NEAR_Z - .27)
    return {};
  for (double x : {-.264, .264})
    for (double y : {-.048, .048})
      for (double z : {-.029, .022})
      {
        const auto p = camera * cv::Vec3d(x, y, z);
        if (p[2] < NEAR_Z)
          return frame;
        const auto uv = lens.Project(p);
        bounds |= cv::Rect(cvFloor(uv.x), cvFloor(uv.y), 2, 2);
      }
  return bounds & frame;
}
} // namespace

Bridges::Bridges(const Scene& scene)
{
  // Each pair identifies the extreme joints on a span, ordered from
  // the outside desk toward the middle. Front joints lie on the first
  // and last two stud rows. Back spans start and end half a straight
  // beyond their outer joints. Both give a 50-stud bearing surface.
  constexpr std::array<std::array<int, 2>, 4> joints{{{7, 9}, {63, 60}, {23, 21}, {45, 48}}};
  for (size_t i = 0; i < joints.size(); ++i)
  {
    const auto [first, last] = joints[i];
    const auto a = scene.Joint(first).translation();
    const auto b = scene.Joint(last).translation();
    const cv::Vec3d along = cv::normalize(b - a);
    const auto normal =
        (scene.Joint(first).rotation() + scene.Joint(last).rotation()) * cv::Vec3d(0, 0, 1);
    const cv::Vec3d across = cv::normalize(normal.cross(along));
    const auto up = along.cross(across);
    const cv::Matx33d axes(along[0], along[1], along[2], across[0], across[1], across[2], up[0],
                           up[1], up[2]);
    // The girder bears directly on the mounting surface.
    m_poses[i] = cv::Affine3d(axes.t(), (a + b) * .5);
  }
}

cv::Mat Bridges::Draw(cv::Mat& image,
                      const cv::Affine3d& fromT0,
                      const Lens& lens,
                      const cv::Mat& depthMm,
                      const cv::Mat& deskInverse,
                      std::span<uint64_t> orbit) const
{
  const bool registered = depthMm.size() == image.size() && depthMm.type() == CV_16U;
  // One inverse-depth buffer across all four spans. Limit the work to
  // the projected strip of track, especially at Falcon's grazing angle.
  cv::Rect bounds;
  std::array<cv::Rect, 4> tiles;
  for (size_t i = 0; i < m_poses.size(); ++i)
  {
    tiles[i] = Bounds(fromT0 * m_poses[i], lens, image.size());
    bounds |= tiles[i];
  }
  if (bounds.empty())
    return {};
  // Sample a 2 x 2 grid at quarter-pixel offsets to keep the small
  // yellow holes and studs from flickering during the turn
  cv::Mat inverse = cv::Mat::zeros(bounds.size() * 2, CV_32F);
  cv::Mat layer(inverse.size(), CV_8UC3);
  for (size_t i = 0; i < m_poses.size(); ++i)
  {
    if (tiles[i].empty())
      continue;
    const auto camera = fromT0 * m_poses[i];
    const auto& faces =
        GirderModel(i % 2, .008 * lens.k(0, 0) / std::max(.05, camera.translation()[2]));
    // Homogeneous rectified pixels relative to the tile bounding box
    const cv::Matx33d tile(2, 0, .5 - 2 * bounds.x, 0, 2, .5 - 2 * bounds.y, 0, 0, 1);
    const auto k = tile * lens.k;
    const cv::Matx33f rays = k * camera.rotation();
    const cv::Vec3f shift = k * camera.translation();
    for (const auto& face : faces)
    {
      std::array<cv::Vec3f, 4> projected;
      int n = 0;
      for (const auto& corner : face.corners)
      {
        const auto p = rays * corner + shift;
        if (p[2] < NEAR_Z)
          break;
        const float z = 1 / p[2];
        projected[n++] = {p[0] * z, p[1] * z, z};
      }
      if (n != 4)
        continue;
      // Outward winding is clockwise in the optical frame when hidden
      const auto a = projected[1] - projected[0], b = projected[3] - projected[0];
      if (a[0] * b[1] < a[1] * b[0])
        RasterFace(inverse, projected.data(), n, &layer, face.color);
    }
  }

  cv::Mat visible;
  if (orbit.empty())
    visible = cv::Mat::zeros(image.size(), CV_16U);
  for (int y = bounds.y; y < bounds.br().y; ++y)
  {
    const int row = 2 * (y - bounds.y);
    const auto* top = inverse.ptr<float>(row);
    const auto* bottom = inverse.ptr<float>(row + 1);
    const auto* measured = registered ? depthMm.ptr<uint16_t>(y) : nullptr;
    const auto* desk = deskInverse.empty() ? nullptr : deskInverse.ptr<float>(y);
    auto* mm = orbit.empty() ? visible.ptr<uint16_t>(y) : nullptr;
    auto* dst = image.ptr<cv::Vec3b>(y);
    for (int j = 0; j < bounds.width; ++j)
    {
      const int x = bounds.x + j;
      const int u = 2 * j;
      const float z = std::max({top[u], top[u + 1], bottom[u], bottom[u + 1]});
      if (!z || (desk && desk[x] > z))
        continue;
      const int optical = cvRound(1000.f / z);
      if (measured && measured[x] && measured[x] + FOREGROUND_MARGIN_MM < optical)
        continue;

      cv::Vec3f sum{};
      int count = 0;
      for (int dy : {0, 1})
        for (int dx : {0, 1})
          if (inverse.at<float>(row + dy, u + dx) > 0)
          {
            sum += cv::Vec3f(layer.at<cv::Vec3b>(row + dy, u + dx));
            ++count;
          }
      if (!orbit.empty())
      {
        // Pack exactly like the live samples so nearer car pixels retain
        // their outline flag and the bridge can hide more distant paint
        auto& cell = orbit[y * image.cols + x];
        const cv::Vec3f under(cell & 255, (cell >> 8) & 255, (cell >> 16) & 255);
        const cv::Vec3b rgb = (sum + under * (4 - count)) * .25f;
        const uint64_t surface =
            (uint64_t{std::bit_cast<uint32_t>(z)} << 32) | (rgb[2] << 16) | (rgb[1] << 8) | rgb[0];
        cell = std::max(cell, surface);
      }
      else
      {
        // Preserve six percent of the source at full coverage. Divide
        // opacity across the four samples so edges fade into the video.
        constexpr float alpha = .94f / 4;
        mm[x] = cv::saturate_cast<uint16_t>(optical);
        dst[x] = sum * alpha + cv::Vec3f(dst[x]) * (1 - count * alpha);
      }
    }
  }
  return visible;
}
} // namespace OASIS::TRAIN
