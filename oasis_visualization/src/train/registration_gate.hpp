/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "localization/exposure.hpp"

#include <map>

namespace OASIS::TRAIN
{
// Pair a measured pose with camera evidence on the original exposure clock.
// Serialize access with the input queue. A legacy producer has no status rows.
class RegistrationGate
{
public:
  using Snapshot = LOCALIZATION::ExposureEstimate;

  // Return the parsed row for immediate cancellation of outstanding holds
  std::optional<Snapshot> Add(const std::string& row, const std::string& id, int64_t received)
  {
    int64_t ns;
    if (!(std::istringstream(row) >> ns))
      return {};
    if (ns <= 0 || m_arrivals.contains(ns))
      return {};
    // Reject cross-wired first rows before binding the persistent stream
    if (!m_active)
    {
      LOCALIZATION::ExposureHistory first;
      if (!first.Add(row, received) || first.At(ns, received).id != id)
        return {};
      m_history = std::move(first);
      m_active = true;
    }
    else if (!m_history.Add(row, received))
      return {};
    m_arrivals.emplace(ns, received);
    // Same capacity as the camera evidence history
    if (m_arrivals.size() > 256)
      m_arrivals.erase(m_arrivals.begin());
    return m_history.At(ns, received);
  }
  static bool Independent(const Snapshot& row)
  {
    return row.camera && row.support == row.exposure && !row.predicted &&
           (row.state == "observed" || row.state == "filtered" || row.state == "moving");
  }
  // Discovery can precede delivery of the first row. Even the first
  // /pose can be a conditional singleton in this case.
  void Expect() { m_expected = true; }
  void Invalidate(int64_t ns) { m_invalid = std::max(ns, m_invalid); }
  bool Exact(int64_t ns, int64_t deadline) const
  {
    return !Active() || Independent(m_history.At(ns, deadline));
  }
  // The predictor supplies eligibility, age, motion and reset gates. The
  // static-image test is separately required to condition on no displacement.
  bool Preview(int64_t ns, int64_t anchor, int64_t deadline) const
  {
    if (anchor <= m_invalid)
      return false;
    if (!Active())
      return true;
    // A prediction explicitly published for this stamp means registration
    // failed. Only extrapolation from an earlier independent fix qualifies.
    auto row = m_arrivals.find(ns);
    if (row != m_arrivals.end() && row->second <= deadline)
      return false;
    const auto estimate = m_history.At(ns, deadline);
    return estimate.camera && estimate.predicted && estimate.support == anchor &&
           !estimate.moving && !estimate.reset && estimate.generation <= anchor &&
           estimate.state == "predicted";
  }
  bool Active() const { return m_active || m_expected; }

private:
  int64_t m_invalid{};
  bool m_expected{};
  bool m_active{};
  std::map<int64_t, int64_t> m_arrivals;
  LOCALIZATION::ExposureHistory m_history;
};
} // namespace OASIS::TRAIN
