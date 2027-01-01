/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "Decode.hpp"

#include <algorithm>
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
std::optional<double> FineOpening(const Report& r)
{
  if (r.product != "las" || r.status || r.id != 7 || r.event != "poll" || r.data.size() != 5 ||
      r.data.front() != 7)
    return {};
  uint32_t code{};
  for (int i = 4; i > 0; --i)
    code = code * 256 + r.data[i];
  if (code > 18000)
    return {};
  return code * (std::numbers::pi / 18000.);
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
  m_missed += m_a.size() + m_w.size();
  m_a.clear();
  m_w.clear();
  m_lastA = m_lastW = 0;
}
std::optional<Pair> Pairing::Add(const Report& r)
{
  if (r.product != "accel" && r.product != "gyro")
    return {};
  if (r.event == "open" || r.event == "remove" || r.event == "unavailable")
  {
    Clear();
    return {};
  }
  const auto words = MotionWords(r.data);
  auto& last = r.product == "accel" ? m_lastA : m_lastW;
  if (!r.valid || r.event != "input" || r.status || r.id || !words || r.stamp <= last)
  {
    Clear();
    ++m_missed;
    return {};
  }
  last = r.stamp;
  auto& target = r.product == "accel" ? m_a : m_w;
  // Mac14,9 delivers bursts of roughly eight samples at 800 Hz. Allow
  // 40 ms of backlog without folding a burst into its final sample.
  target.push_back({r.stamp, *words});
  while (target.size() > 32 || target.back().time - target.front().time > 40000000)
  {
    target.pop_front();
    ++m_missed;
  }
  while (!m_a.empty() && !m_w.empty())
  {
    const auto a = m_a.front(), w = m_w.front();
    auto& older = a.time < w.time ? m_a : m_w;
    const auto newer = std::max(a.time, w.time);
    const auto delta = std::abs(a.time - w.time);
    // With half-period phasing, sub-tick jitter alternates which sample
    // appears closest. Preserve one-to-one order in that case. Drop the
    // leading sample only for a clear (at least twofold) improvement or
    // a breach of the independent 4 ms limit.
    const bool closer =
        older.size() > 1 && delta > 0 && std::abs(older[1].time - newer) <= delta / 2;
    if (delta > 4000000 || closer)
    {
      older.pop_front();
      ++m_missed;
      continue;
    }
    m_a.pop_front();
    m_w.pop_front();
    return Pair{a.time, w.time, a.words, w.words};
  }
  return {};
}
} // namespace OASIS::SPU
