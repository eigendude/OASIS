/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <cmath>
#include <cstdint>
#include <optional>

namespace OASIS::Camera
{
// Select original exposures before the mailbox. Compare host PTS so a
// dropped callback does not cost another publication or shift timestamps.
class FrameCadence
{
public:
  // Host PTS in ns, positive capture rate in Hz and samples per publication
  bool Select(int64_t pts, int fps, int stride)
  {
    // Half a capture period tolerates quantization and frame period jitter
    constexpr int64_t nsPerSecond = 1'000'000'000;
    const int64_t minimum = (nsPerSecond * stride - nsPerSecond / 2) / fps;
    if (stride > 1 && m_last && pts - *m_last < minimum)
      return false;
    m_last = pts;
    return true;
  }

private:
  std::optional<int64_t> m_last;
};

// Maps host-clock presentation time using a contemporaneous ROS clock pair
class CaptureClock
{
public:
  // All inputs are nanoseconds. Negative timestamps are invalid
  std::optional<int64_t> Map(int64_t pts, int64_t host, int64_t ros)
  {
    m_changed = false;
    if (pts < 0 || host < pts || ros < host - pts)
      return {};
    const int64_t offset = ros - host;
    // A 100 ms wall/host offset change exceeds normal clock sampling jitter
    constexpr int64_t jumpNs = 100'000'000;
    if (m_offset &&
        (std::abs(static_cast<long double>(offset) - *m_offset) > jumpNs || pts <= m_previousPts))
    {
      m_changed = true;
      m_offset.reset();
      m_previousPts = -1;
      return {};
    }
    m_offset = offset;
    m_previousPts = pts;
    return ros - (host - pts);
  }
  bool Changed() const { return m_changed; }

private:
  std::optional<int64_t> m_offset;
  int64_t m_previousPts{-1};
  bool m_changed{};
};
} // namespace OASIS::Camera
