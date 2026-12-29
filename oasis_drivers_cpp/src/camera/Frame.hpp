/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera/Nv12.hpp"

namespace OASIS::Camera
{
struct CaptureConfig
{
  // Empty selects the built-in wide angle camera, otherwise exact device UID
  std::string uid;
  // Visible width and height in pixels, positive and even
  int width, height;
  // Requested positive integral frames per second
  int fps;
  // Desired uncompressed output FourCC or "auto" to prefer the native range
  std::string pixelFormat{"auto"};
};

struct FrameClock
{
  // Camera callback count, capture clock epoch and converted host PTS in ns
  int64_t sequence{}, generation{}, sensor{};
  // Steady entry, host arrival, paired host bracket and Unix read in ns
  int64_t entry{}, arrival{}, before{}, after{}, wall{};
  // CoreMedia PTS ticks, ticks per second and nominal sample duration in ns
  int64_t value{}, scale{}, duration{};
};

// Owns one capture sample and its attachments until the last reference drops
class Frame
{
public:
  virtual ~Frame() = default;
  // EXIF integration time in ns, zero when unknown
  virtual int64_t ExposureNs() const { return 0; }
  virtual Color GetColor() const = 0;
  // Empty destinations skip that branch, leaving pixel memory unlocked if idle
  virtual void Write(std::span<uint8_t> nv12,
                     std::span<uint8_t> bgr,
                     BgrConverter& converter,
                     const Interpretation& color) const = 0;
  // Presentation time mapped to nonnegative system/ROS nanoseconds
  const int64_t stamp;
  const FrameClock clock;

protected:
  explicit Frame(int64_t ns, FrameClock timing = {}) : stamp(ns), clock(timing) {}
};

} // namespace OASIS::Camera
