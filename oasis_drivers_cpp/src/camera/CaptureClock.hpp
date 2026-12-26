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
