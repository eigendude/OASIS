/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "native_history.hpp"

#include <bit>
#include <stdexcept>

namespace OASIS::TRAIN
{
NativeHistory::NativeHistory(OpticalHistory initial) : m_history(std::move(initial))
{
}

void NativeHistory::Enable(uint8_t source, NativeEpoch epoch)
{
  if (!std::has_single_bit(source) || source > 16 || epoch.publisher.empty() ||
      epoch.calibration.size() != 64 || !m_epochs.emplace(source, std::move(epoch)).second)
    throw std::invalid_argument("Expected one explicit lifetime per channel");
}

void NativeHistory::Expire(uint8_t source, int64_t from, int64_t through)
{
  for (auto& [key, last] : m_native)
    if ((!source || key.second == source) && key.first >= from && key.first <= through &&
        last.event.provisional && !last.withheld)
    {
      m_history.Retract(key.first, key.second);
      last.withheld = true;
    }
}

void NativeHistory::Retire(uint8_t source)
{
  Expire(source, 0, INT64_MAX);
  m_epochs.erase(source);
  std::erase_if(m_native, [=](const auto& item) { return item.first.second == source; });
}

bool NativeHistory::Owns(const Key& key) const
{
  const auto it = m_native.find(key);
  return it != m_native.end() && !it->second.withheld;
}

void NativeHistory::Trim(int64_t ns)
{
  // Match the three-second replay horizon even for an all-retracted stream
  m_latest = std::max(ns, m_latest);
  while (!m_native.empty() && (m_native.begin()->first <= m_history.m_cut ||
                               m_latest - m_native.begin()->first.first > 3000000000LL))
    m_native.erase(m_native.begin());
}

bool NativeHistory::Legacy(const OpticalEvent& event)
{
  if (event.ns <= 0 || m_latest - event.ns > 3000000000LL || Owns({event.ns, event.source}) ||
      !m_history.Insert(event))
    return false;
  Trim(event.ns);
  return true;
}

bool NativeHistory::Retract(int64_t ns, uint8_t source)
{
  return !Owns({ns, source}) && m_history.Retract(ns, source);
}

const char* NativeHistory::Native(const NativeUpdate& row)
{
  const auto& e = row.event;
  const Key key{e.ns, e.source};
  auto camera = m_epochs.find(e.source);
  if (camera == m_epochs.end() || camera->second != row.epoch)
    return "epoch";
  if (key <= m_history.m_cut || e.ns <= 0 || m_latest - e.ns > 3000000000LL || row.sensorNs <= 0 ||
      row.revision == 0 || row.digest.size() != 64)
    return "invalid";
  auto it = m_native.find(key);
  if (it != m_native.end())
  {
    const auto& last = it->second;
    if (last.sequence != row.sequence || last.sensorNs != row.sensorNs)
      return "identity";
    if (row.revision <= last.revision)
      return row.digest == last.digest ? "duplicate" : "conflict";
    if (row.parent != last.digest)
      return "parent";
    if (!last.event.provisional && e.provisional)
      return "downgrade";
  }
  else
  {
    if (row.revision != 1 || !row.parent.empty())
      return "parent";
    // Bound retained tombstones too, including a run with no usable fixes
    if (m_native.size() >= 512 && m_native.begin()->first.first >= e.ns - 3000000000LL)
      return "capacity";
    for (const auto& [k, prior] : m_native)
      if (k.second == e.source &&
          (prior.sensorNs == row.sensorNs || prior.sequence == row.sequence))
        return "identity";
  }

  // Replace an exact legacy result only on this private branch. An invalid
  // replacement restores the old entry without mutating any later result.
  auto& log = m_history.m_log;
  const auto legacy = log.find(key);
  if (!Owns(key) &&
      (row.withheld || (e.provisional && legacy != log.end() && !legacy->second.event.provisional)))
  {
    // Keep the exact decoded result. A later exact native child may still
    // reference this payload, even if it could not contribute a likelihood.
    auto copy = row;
    copy.withheld = true;
    m_native.insert_or_assign(key, std::move(copy));
    Trim(e.ns);
    return "withheld";
  }
  auto prior = log.extract(key);
  if (row.withdrawn || row.withheld)
  {
    if (!prior.empty())
      m_history.Replay(log.lower_bound(key));
  }
  else if (!m_history.Insert(e))
  {
    if (!prior.empty())
      log.insert(std::move(prior));
    return "invalid";
  }
  m_native.insert_or_assign(key, row);
  Trim(e.ns);
  return row.withheld    ? "withheld"
         : row.withdrawn ? "withdrawn"
         : e.provisional ? "provisional"
                         : "exact";
}
} // namespace OASIS::TRAIN
