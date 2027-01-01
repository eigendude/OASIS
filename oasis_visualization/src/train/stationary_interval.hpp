/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <chrono>
#include <deque>
#include <optional>

namespace OASIS::TRAIN
{
// Track uninterrupted stationary decisions on the sensor clock. Queries
// may lag the IMU. A later sample cannot cover an earlier exposure.
class StationaryInterval
{
  using Ns = std::chrono::nanoseconds;

public:
  struct Window
  {
    // First stationary sample in the continuous run, sensor ns
    Ns since;
    // Image time covered by this run, sensor ns
    Ns exposure;
    // Latest causal IMU sample in this run, sensor ns
    Ns last;
  };

  void Observe(Ns stamp, bool stationary)
  {
    if (stamp <= Ns::zero() || (!m_samples.empty() && stamp <= m_samples.back().stamp))
    {
      m_samples.clear();
      return;
    }
    std::optional<Ns> since;
    if (stationary)
    {
      since = stamp;
      if (!m_samples.empty() && stamp - m_samples.back().stamp <= MAX_GAP)
        since = m_samples.back().since.value_or(stamp);
    }
    m_samples.push_back({stamp, since});
    // Two seconds at 100 Hz covers the image queue and presentation delay
    if (m_samples.size() > 200)
      m_samples.pop_front();
  }

  std::optional<Window> At(Ns exposure) const
  {
    for (auto it = m_samples.rbegin(); it != m_samples.rend(); ++it)
    {
      if (it->stamp > exposure)
        continue;
      if (!it->since || exposure - it->stamp > MAX_GAP)
        break;
      return Window{*it->since, exposure, it->stamp};
    }
    return {};
  }

private:
  // Allow two 15 Hz frame periods, rounded up to 135 ms
  static constexpr auto MAX_GAP = std::chrono::milliseconds(135);
  struct Sample
  {
    Ns stamp;
    std::optional<Ns> since;
  };
  std::deque<Sample> m_samples;
};
} // namespace OASIS::TRAIN
