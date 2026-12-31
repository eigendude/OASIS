/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "rails.hpp"
#include "registration.hpp"

#include <span>

namespace OASIS::TRAIN
{
struct TagCorners
{
  std::array<cv::Vec3d, 4> points{};
  PrintInfo info;
  // Mapped physical corners in T0 metres, independent of optical residuals
  std::array<cv::Vec3d, 4> physical{};
  int wallPixels{}; // Measured W0 samples sharing the display plane, zero without support
  bool attached{}; // This draw uses locally supported wall depth
  cv::Vec3d& operator[](size_t i) { return points[i]; }
  const cv::Vec3d& operator[](size_t i) const { return points[i]; }
};
using HallwayTags = std::vector<TagCorners>;

// Upright label in pixels, avoiding occupied orbit tiles and the TV above its hanging sheet
cv::Rect HallwayLabelBounds(cv::Size frame,
                            int id,
                            cv::Rect pattern,
                            std::span<const cv::Rect> occupied = {},
                            bool television = false);

// Lift the mapped optical rays onto the local W0 surface for one orbit
// frame. Only use registered rectified RGB Z in mm from this exposure.
// Optional backing takes only supported source samples in the display layer.
// On insufficient support the optical corners are left untouched.
bool AttachWallPrint(TagCorners& tag,
                     const cv::Mat& depthMm,
                     const cv::Affine3d& fromT0,
                     const Lens& lens,
                     HudDepth* backing = nullptr);

// Draw the frame's resolved prints in the virtual camera. The upper
// 32 bits of each destination sample contain inverse optical metres.
void DrawOrbitTags(cv::Mat& image,
                   std::span<const TagCorners> tags,
                   const cv::Affine3d& view,
                   const Lens& lens,
                   std::span<const uint64_t> nearest);
} // namespace OASIS::TRAIN
