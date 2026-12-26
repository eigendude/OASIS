/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <optional>

namespace OASIS::Camera
{
// One producer and one consumer. Drop telemetry on saturation, never wait
template<typename T, size_t Capacity>
class TimingQueue
{
public:
  bool Push(const T& row)
  {
    const auto end = m_end.load(std::memory_order_relaxed);
    if (end - m_begin.load(std::memory_order_acquire) == Capacity)
    {
      ++lost;
      return false;
    }
    m_rows[end % Capacity] = row;
    m_end.store(end + 1, std::memory_order_release);
    return true;
  }

  std::optional<T> Pop()
  {
    const auto begin = m_begin.load(std::memory_order_relaxed);
    if (begin == m_end.load(std::memory_order_acquire))
      return {};
    auto row = m_rows[begin % Capacity];
    m_begin.store(begin + 1, std::memory_order_release);
    return row;
  }

  // Total failed writes since construction
  std::atomic<uint64_t> lost{};

private:
  static_assert(Capacity > 0 && (Capacity & (Capacity - 1)) == 0);
  std::array<T, Capacity> m_rows{};
  std::atomic<size_t> m_begin{}, m_end{};
};

// Measure intervals on a single continuous steady timeline in ns
inline int64_t Tick()
{
  using namespace std::chrono;
  return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

struct PublicationTiming
{
  // Original ROS header ns. All subsequent markers are steady ns or zero
  int64_t stamp{};
  // Mailbox consumption, pixel processing bounds and sample release
  int64_t take{}, pixels{}, converted{}, released{};
  // ROS publish calls, including synchronous middleware work
  int64_t meta{}, metadataEnd{}, info{}, infoEnd{};
  // VideoToolbox input conversion, submit, return, output and drain
  int64_t encode{}, submit{}, sent{}, complete{}, drained{};
  // Packet publish and worker return
  int64_t packet{}, packetEnd{}, done{};
  // HEVC transport counter (-1 if idle), bytes and current reader count
  int64_t pts{-1}, bytes{}, readers{};
};
} // namespace OASIS::Camera
