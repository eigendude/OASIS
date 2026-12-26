/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera_guide.hpp"

namespace OASIS::TRAIN
{
// A rigid, display-only mesh in the supplied GLB axes (port, up, bow)
class FalconModel
{
public:
  explicit FalconModel(const std::string& path);

  // Original unsimplified dimensions and camera center in model metres
  cv::Vec3d Extent() const { return m_high - m_low; }
  cv::Vec3d Anchor() const { return m_anchor; }
  const cv::Affine3d& ToOptical() const { return m_toOptical; }

  // Camera maps GLB to destination optical metres. Draw into the
  // orbit's packed inverse depth, surface flag and BGR buffer.
  cv::Rect Bounds(cv::Size size, const cv::Affine3d& camera, const Lens& lens) const;
  void Draw(cv::Size size,
            const cv::Affine3d& camera,
            const Lens& lens,
            std::span<uint64_t> pixels) const;

private:
  struct Triangle
  {
    cv::Vec3i index; // Zero-based indices into this level
    cv::Vec3f normal; // Unit face normal in model space
    cv::Vec3f color; // Base material in display BGR, 0 to 255
  };
  struct Level
  {
    float pitch{}; // Offline vertex cluster pitch in metres
    std::vector<cv::Vec3f> points; // Model metres
    std::vector<Triangle> faces; // Exterior triangles
  };

  cv::Vec3d m_low, m_high, m_anchor;
  cv::Affine3d m_toOptical;
  std::array<Level, 2> m_levels;
};

// One exposure only. Never retain the registration in the cached model.
class FalconView
{
public:
  FalconView(const FalconModel& model,
             const cv::Affine3d& opticalInT0,
             const CameraGuide& physical);

  const FalconModel& hull; // Immutable geometry in GLB coordinates
  cv::Affine3d inT0; // T0 from model, metres
  cv::Affine3d optical; // T0 from camera, origin at the turret mount
  const CameraGuide& guide; // Cached in Falcon optical coordinates

  // Pack just the live tile into the same depth format as the orbit
  void DrawLive(cv::Mat& image,
                const cv::Mat& depthMm,
                const HudDepth& paint,
                const cv::Affine3d& view,
                const Lens& lens) const;
  void DrawGuide(cv::Size size,
                 const cv::Affine3d& view,
                 const Lens& lens,
                 std::span<uint64_t> pixels) const;
};
} // namespace OASIS::TRAIN
