/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "hud_depth.hpp"

#include <functional>
#include <memory>
#include <span>
#include <string>

namespace OASIS::TRAIN
{
// Projection from a rectified Kinect exposure into the virtual HUD
struct OrbitProjection
{
  cv::Matx33f rays; // Pixel to homogeneous destination ray, Z in metres per metre
  cv::Vec3f offset; // Projected source origin, third component in metres
  cv::Matx33f world; // Pixel to world direction per metre of source optical Z
  float eyeY; // Source optical centre in world metres
  float scale; // Destination / source focal length, positive
  bool showWall; // Virtual eye is on the front side of the printed board
};

// One ordered producer for the tabletop and one ordered consumer for the
// orbit. They may run concurrently and use separate queues and scratch.
class HallwayGpu
{
public:
  // Report first completed dispatches and errors to the owner
  using Report = std::function<void(bool success, const std::string& message)>;
  static std::shared_ptr<HallwayGpu> Create(Report report);
  virtual ~HallwayGpu() = default;

  // Packed depth and colour remain mapped through the CPU overlay passes,
  // until the next projection. An empty result requests CPU rendering.
  virtual std::span<uint64_t> Project(const cv::Mat& image,
                                      const cv::Mat& depth,
                                      const HudDepth& paint,
                                      const OrbitProjection& projection) = 0;

  // Resolve measured objects and missing samples within a dilated mask.
  // Offsets are in pixels, sorted by increasing squared distance.
  virtual bool Fill(const cv::Mat& samples,
                    const cv::Mat& depth,
                    const cv::Rect& bounds,
                    std::span<const cv::Point> offsets,
                    cv::Mat& mask,
                    cv::Mat* objectMm) = 0;
};
} // namespace OASIS::TRAIN
