/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See DOCS/LICENSING.md for more information.
 */
#pragma once

#include <stdint.h>

namespace OASIS
{
// Immediate tasks poll continuously. Estimate the fraction of time lost to
// work above the fastest polling rate, including interrupts and serial waits.
class CpuLoad
{
public:
  // A retained Uno can already be busy when the bridge replays the
  // interval. Discard the partial sample but keep the fastest block.
  void RestartWindow()
  {
    m_blocks = 0;
    m_elapsedUs = 0;
    m_passes = 0;
    m_started = false;
  }

  // Group 16 passes to average out the Uno's 4 us micros() resolution
  bool BlockComplete() { return ++m_passes == 16; }

  void Observe(uint32_t nowUs)
  {
    m_passes = 0;
    const uint32_t elapsed = nowUs - m_previousUs;
    m_previousUs = nowUs;
    if (m_started)
    {
      if (elapsed < m_fastestUs)
        m_fastestUs = elapsed;
      m_elapsedUs += elapsed;
      ++m_blocks;
    }
    m_started = true;
  }

  // Return whole percent, or 255 before the first complete measurement
  uint8_t Sample()
  {
    if (m_elapsedUs < 100)
      return 255;

    const uint32_t busyUs = m_elapsedUs - m_blocks * m_fastestUs;
    // Divide in microseconds per percent to avoid overflowing long windows
    const uint32_t unit = m_elapsedUs / 100;
    const uint32_t percent = (busyUs + unit / 2) / unit;
    m_blocks = 0;
    m_elapsedUs = 0;
    return percent > 100 ? 100 : percent;
  }

private:
  uint32_t m_previousUs{0};
  uint32_t m_fastestUs{UINT32_MAX};
  uint32_t m_elapsedUs{0};
  uint32_t m_blocks{0};
  uint8_t m_passes{0};
  bool m_started{false};
};
} // namespace OASIS
