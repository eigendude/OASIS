/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "rails.hpp"

#include <span>
#include <string>
#include <vector>

namespace OASIS::TRAIN
{
class HallwayGpu;

// Recover conservative optical depth in mm from an unmarked BGR8 Kinect
// frame if the registered metric packet for this exposure did not arrive.
cv::Mat DepthFromViridis(const cv::Mat& bgr);

// Conservative Kinect wall rejection boundary, 40 mm behind the nominal
// rail centre. The apartment wall itself is at Y = 0.
inline constexpr float WALL_Y = .140f;

// Select Hallway samples above the mapped desktops on the rectified
// color grid. The result is an 8-bit mask for copying original BGR pixels.
cv::Mat TabletopMask(const cv::Mat& viridis,
                     const cv::Mat& depthMm,
                     const cv::Affine3d& fromT0,
                     const Lens& lens,
                     std::span<const cv::Affine3d> desks,
                     cv::Mat* objectMm = nullptr,
                     HallwayGpu* gpu = nullptr);

// Indexed, metre-scale triangles shaded like registered Kinect depth
class DepthMesh
{
public:
  // Plain OBJ with XYZ positions and one-based triangle indices
  explicit DepthMesh(const std::string& path);

  // Each transform maps mesh coordinates into T0 in metres.
  // Opacity in [0, 1] applies once to the nearest visible surface.
  // The optional registered image is optical depth in mm, zero if missing.
  // Return the nearest inverse metres for subsequent geometry.
  cv::Mat Draw(cv::Mat& image,
               const cv::Affine3d& fromT0,
               const Lens& lens,
               std::span<const cv::Affine3d> poses,
               const cv::Mat& depthMm = {},
               double opacity = 1.,
               HudDepth* capture = nullptr) const;

  std::span<const cv::Vec3d> Vertices() const { return m_vertices; }
  std::span<const cv::Vec3i> Triangles() const { return m_triangles; }

  // Add instances to a shared CV_32F buffer of nearest inverse metres
  void Rasterize(cv::Mat& nearest,
                 const cv::Affine3d& fromT0,
                 const Lens& lens,
                 std::span<const cv::Affine3d> poses) const;

private:
  std::vector<cv::Vec3d> m_vertices;
  std::vector<cv::Vec3i> m_triangles;
};
} // namespace OASIS::TRAIN
