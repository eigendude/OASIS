/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <cstdint>

#include <opencv2/core.hpp>

namespace OASIS::TRAIN
{
// Depth of the visible HUD paint for a single captured frame. Independent
// of registered sensor depth so compositing never changes occlusion tests.
struct HudDepth
{
  enum Surface : uint8_t
  {
    Scene, // Ordinary depth samples, including desks and rails
    Print, // Wall checkerboard and its detection marks hidden from behind
    Boxcar // Visible body pixels that contribute to the screen outline
  };

  explicit HudDepth(cv::Size size)
    : mm(cv::Mat::zeros(size, CV_16U)), surface(cv::Mat::zeros(size, CV_8U))
  {
  }

  cv::Mat mm; // Optical millimetres at a painted pixel, zero to use Kinect
  cv::Mat surface; // Surface at each source pixel, initially Scene

  // Coverage buffers include padding for antialiasing and clipping. Only
  // assign depth to pixels that actually changed in the displayed tile.
  void Record(const cv::Rect& bounds,
              const cv::Mat& before,
              const cv::Mat& after,
              const cv::Mat& opticalMm,
              bool wall = false)
  {
    for (int y = 0; y < bounds.height; ++y)
    {
      const auto* a = before.ptr<cv::Vec3b>(y);
      const auto* b = after.ptr<cv::Vec3b>(y);
      const auto* z = opticalMm.ptr<uint16_t>(y);
      auto* out = mm.ptr<uint16_t>(bounds.y + y) + bounds.x;
      auto* kind = surface.ptr<uint8_t>(bounds.y + y) + bounds.x;
      for (int x = 0; x < bounds.width; ++x)
        if (z[x] && a[x] != b[x])
        {
          out[x] = z[x];
          kind[x] = wall ? Print : Scene;
        }
    }
  }
};
} // namespace OASIS::TRAIN
