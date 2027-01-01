/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "Decode.hpp"

#include <bit>
#include <cmath>
#include <numbers>

namespace OASIS::SPU
{
std::optional<std::array<int32_t, 3>> MotionWords(std::span<const uint8_t> bytes)
{
  // Apple vendor payload candidate layout. Require the complete envelope.
  if (bytes.size() != 22)
    return {};
  std::array<int32_t, 3> words{};
  size_t i = 6;
  for (auto& word : words)
  {
    uint32_t bits = 0;
    for (unsigned shift = 0; shift < 32; shift += 8)
      bits |= uint32_t(bytes[i++]) << shift;
    word = std::bit_cast<int32_t>(bits);
  }
  return words;
}
std::optional<double> Opening(const Report& r)
{
  // Sensor page 0x8a, input report 1, 9 bits in [0,360] degrees.
  // The laptop cannot physically open beyond a straight angle.
  if (r.product != "las" || r.status || r.id != 1 || r.data.size() != 3 || r.data.front() != 1 ||
      !((r.event == "input" && r.valid) || r.event == "poll"))
    return {};
  unsigned degrees = r.data[1] + ((r.data[2] & 1u) << 8);
  if (degrees > 180)
    return {};
  return degrees * std::numbers::pi / 180.;
}
void Pairing::Clear()
{
  m_missed += m_a.has_value() + m_w.has_value();
  m_a.reset();
  m_w.reset();
}
std::optional<Pair> Pairing::Add(const Report& r)
{
  if (r.product != "accel" && r.product != "gyro")
    return {};
  if (!r.valid || r.event != "input" || r.status || r.id || !MotionWords(r.data))
  {
    Clear();
    ++m_missed;
    return {};
  }
  auto& target = r.product == "accel" ? m_a : m_w;
  if (target)
    ++m_missed;
  target = r;
  if (!m_a || !m_w)
    return {};
  // Refuse more than half the observed 8000 us registry interval of skew
  if (std::abs(m_a->stamp - m_w->stamp) > 4000000)
  {
    (m_a->stamp < m_w->stamp ? m_a : m_w).reset();
    ++m_missed;
    return {};
  }
  Pair pair{m_a->stamp, m_w->stamp, *MotionWords(m_a->data), *MotionWords(m_w->data)};
  m_a.reset();
  m_w.reset();
  return pair;
}
} // namespace OASIS::SPU
