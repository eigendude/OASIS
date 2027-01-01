/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "Reader.hpp"

#include <array>
#include <deque>
#include <optional>
#include <span>

namespace OASIS::SPU
{
// Raw signed fixed-point words, without a claim about units or axis order
std::optional<std::array<int32_t, 3>> MotionWords(std::span<const uint8_t> bytes);
std::optional<double> Opening(const Report& report);

// Mac14,9 polled LAS 7. Hundredths of a degree, converted to radians.
std::optional<double> FineOpening(const Report& report);

struct Pair
{
  int64_t accel{}, gyro{}; // Separate source Unix ns
  std::array<int32_t, 3> a{}, w{}; // Raw signed codes
};
class Pairing
{
public:
  // Each report can belong to one pair at most
  std::optional<Pair> Add(const Report& report);
  uint64_t Missed() const { return m_missed; }
  void Clear();

private:
  struct Sample
  {
    int64_t time{};
    std::array<int32_t, 3> words{};
  };
  std::deque<Sample> m_a, m_w;
  int64_t m_lastA{}, m_lastW{};
  uint64_t m_missed{};
};
} // namespace OASIS::SPU
