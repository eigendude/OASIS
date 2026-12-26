/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace OASIS::DEPTH
{
// Version 1 carries one independent, tightly packed 16UC1 little-endian
// registered image in mm. Zero is missing. The resolution and units are
// part of the format, never inferred from packet contents.
inline constexpr char FORMAT[] = "16UC1; oasis metric_qhd_v1";
inline constexpr unsigned WIDTH = 960;
inline constexpr unsigned HEIGHT = 540;
inline constexpr unsigned PIXELS = WIDTH * HEIGHT;

// Keep one instance per worker. The time argument is the original exposure
// in ns. The caller must discard all output on failure.
class Encoder
{
public:
  bool Encode(std::span<const uint8_t> image, int64_t ns, std::vector<uint8_t>& packet);

private:
  std::array<std::vector<uint8_t>, 6> m_groups;
  std::vector<uint8_t> m_tail, m_mask;
};

class Decoder
{
public:
  bool Decode(std::span<const uint8_t> packet, int64_t ns, std::span<uint8_t> image);

private:
  std::vector<uint8_t> m_residuals, m_mask;
};
} // namespace OASIS::DEPTH
