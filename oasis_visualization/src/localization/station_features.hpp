/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera.hpp"

#include <array>
#include <cmath>

namespace OASIS::LOCALIZATION
{
// Optional payload only. An enclosing record supplies the exposure and
// registration identities. This never changes the 512 byte direct ABI.
using StationPoints = std::array<StationCorner, 24>;
// Visible bits, schema version, then 24 little-endian (u64,v64,phase)
// triples. Pixel rounding error at most 1/128 px per axis.
using StationPayload = std::array<uint8_t, 148>;

inline std::optional<StationPayload> PackStation(const StationPoints& points)
{
  StationPayload data{};
  data[3] = 1;
  for (size_t i = 0; i < points.size(); ++i)
  {
    const auto& [p, contrast, visible] = points[i];
    if (!visible)
      continue;
    if (!(p.x >= 0 && p.x < 640 && p.y >= 0 && p.y < 480) || contrast < -255 || contrast > 255)
      return {};
    data[i / 8] |= 1u << (i % 8);
    auto j = 4 + 6 * i;
    const auto x = int(std::lround(64 * p.x)), y = int(std::lround(64 * p.y));
    if (x >= 640 * 64 || y >= 480 * 64)
      return {};
    for (int v : {x, y, int(contrast)})
    {
      data[j++] = uint8_t(v);
      data[j++] = uint8_t(uint16_t(v) >> 8);
    }
  }
  return data;
}

inline std::optional<StationPoints> UnpackStation(std::span<const uint8_t> data)
{
  if (data.size() != StationPayload{}.size() || data[3] != 1)
    return {};
  StationPoints points{};
  for (size_t i = 0; i < points.size(); ++i)
  {
    const auto j = 4 + i * 6;
    const auto word = [&](size_t n) { return uint16_t(data[n] + 256 * data[n + 1]); };
    auto& c = points[i];
    c.visible = (data[i / 8] & (1u << (i % 8))) != 0;
    c.pixel = {word(j) / 64.f, word(j + 2) / 64.f};
    c.contrast = int16_t(word(j + 4));
    if (c.pixel.x >= 640 || c.pixel.y >= 480 || c.contrast < -255 || c.contrast > 255 ||
        (!c.visible && (c.pixel.x || c.pixel.y || c.contrast)))
      return {};
  }
  return points;
}
} // namespace OASIS::LOCALIZATION
