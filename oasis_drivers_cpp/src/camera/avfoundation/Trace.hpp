/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera/Timing.hpp"

#include <cstdio>
#include <string>

namespace OASIS::Camera
{
struct SampleTiming
{
  // Unique callback number, clock generation and mapped ROS ns (-1 if absent)
  int64_t sequence{}, generation{}, stamp{-1};
  // Exact presentation CMTime fields and sample duration in ns
  int64_t value{}, scale{}, epoch{}, flags{}, duration{};
  // Converted PTS, callback entry, host tick before and after the ROS read
  int64_t converted{}, arrival{}, before{}, wall{}, after{};
  // Steady ns at entry, admission attempt and exit, prior displaced ROS ns
  int64_t entry{}, put{}, end{}, displaced{-1};
  // 0 accepted, 1 late, 2 buffers, 3 discontinuity, 4 other drop,
  // 5 invalid time, 6 invalid format
  int64_t result{};
  // Native IOSurface ID, EXIF exposure ns and ISO, zero when unavailable
  int64_t surface{}, exposure{}, iso{};
};

// Two bounded channels drained by the session control thread. No image data
class Trace
{
public:
  ~Trace();
  // Enable once per rising edge, return the private log path when opened
  std::string Poll(bool requested);
  // Control-thread drain, also consumed during clean shutdown
  void Drain();
  std::atomic<bool> enabled{};
  // 256 rows per source cover more than eight seconds at 30 Hz
  TimingQueue<SampleTiming, 256> samples;
  TimingQueue<PublicationTiming, 256> publications;
  // Last serial-queue probe delay in ns and process thermal state (0..3)
  std::atomic<int64_t> queueNs{-1}, thermal{-1};
  // File creation, write or close failures
  std::atomic<uint64_t> errors{};

private:
  void Close();
  FILE* m_file{};
  bool m_requested{};
  size_t m_rows{};
};
} // namespace OASIS::Camera
