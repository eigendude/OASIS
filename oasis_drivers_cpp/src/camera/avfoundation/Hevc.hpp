/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera/Timing.hpp"

#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace OASIS::Camera
{
// Synchronous hardware encoding for independently decodable camera pictures
class Hevc
{
public:
  // Even pixel dimensions and bit/s on the transport's 100 Hz clock
  Hevc(int width, int height, int bitRate);
  ~Hevc();

  // One tightly packed BGR8 picture in, one Annex B keyframe out
  std::vector<uint8_t> Encode(std::span<const uint8_t> bgr,
                              int64_t pts,
                              PublicationTiming* timing = nullptr);

private:
  class Impl;
  std::unique_ptr<Impl> m_impl;
};
} // namespace OASIS::Camera
