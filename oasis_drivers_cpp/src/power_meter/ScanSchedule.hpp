/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <stop_token>

namespace OASIS::PowerMeter
{
// Schedule on steady time only. Acquisition stamps belong to the device reader.
// A late completion can trigger one immediate scan. Discard accumulated timer
// debt so an overrun cannot generate a burst of synthetic catch-up work.
class ScanSchedule
{
public:
  using Clock = std::chrono::steady_clock;

  static Clock::time_point Next(Clock::time_point scheduled,
                                Clock::time_point completed,
                                Clock::duration period)
  {
    return std::max(scheduled + period, completed);
  }

  template<typename Acquire>
  static void Run(std::stop_token stop, Clock::duration period, Acquire acquire)
  {
    RunTimed(stop, period, [&](Clock::time_point) { return acquire(); });
  }

  template<typename Acquire>
  static void RunTimed(std::stop_token stop, Clock::duration period, Acquire acquire)
  {
    std::mutex mutex;
    std::condition_variable_any wake;
    std::unique_lock lock(mutex);
    auto due = Clock::now() + period;
    while (!stop.stop_requested())
    {
      wake.wait_until(lock, stop, due, [] { return false; });
      if (stop.stop_requested() || !acquire(due + period))
        return;
      due = Next(due, Clock::now(), period);
    }
  }
};
} // namespace OASIS::PowerMeter
