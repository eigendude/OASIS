// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "../worker/attachment.hpp"

#include <chrono>
#include <thread>

// Benchmark only. Source records and clocks are immutable. The separate
// deadline is local to the paced copy experiment, never a new exposure TTL.
extern "C" bool rail_pace(station::optional::Attachment* target,
                          const Byte* frames,
                          const Byte* records,
                          Tick* samples,
                          int count)
{
  using namespace std::chrono;
  using station::optional::Attachment;
  if (!target || !frames || !records || !samples || count < 1)
    return false;
  auto start = steady_clock::now();
  for (int i = 0; i < count; ++i)
  {
    std::this_thread::sleep_until(start + nanoseconds(i * 33333333LL));
    timespec before{}, after{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &before);
    auto t = Attachment::now();
    target->stage(frames + i * 461056, records + i * 512, 3, 235, t + 100000000);
    auto released = Attachment::now();
    target->released();
    auto end = Attachment::now();
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &after);
    samples[4 * i] = t;
    samples[4 * i + 1] = released;
    samples[4 * i + 2] = end;
    samples[4 * i + 3] =
        (after.tv_sec - before.tv_sec) * 1000000000LL + after.tv_nsec - before.tv_nsec;
  }
  return true;
}
