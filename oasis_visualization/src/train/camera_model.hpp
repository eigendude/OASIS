/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera_guide.hpp"

#include <string_view>

namespace OASIS::TRAIN
{
// Rigid, display-only camera mesh, in model metres
class CameraModel
{
public:
  size_t Triangles() const { return m_levels.front().faces.size(); }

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

protected:
  CameraModel() = default;
  friend class DeskModel;
  void Load(class GlbAsset&& asset);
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
    void Add(cv::Vec3i index, cv::Vec3f color);
  };

  cv::Vec3d m_low, m_high, m_anchor;
  cv::Affine3d m_toOptical;
  std::array<Level, 2> m_levels;
};

class FalconModel final : public CameraModel
{
public:
  explicit FalconModel(const std::string& path);
};

class CameraModule final : public CameraModel
{
public:
  CameraModule(const std::string& path, std::string_view marker);
};

// Independently articulated GLB parts in the same hinge-local frame
class DeskModel
{
public:
  explicit DeskModel(const std::string& path);
  CameraModel base, panel;
  cv::Vec3d anchor; // Lens marker in the upright panel, metres from hinge
};
} // namespace OASIS::TRAIN
