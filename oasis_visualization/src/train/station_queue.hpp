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
#include <memory>

namespace OASIS::TRAIN
{
// Single producer, single consumer. The owner transfers immutable work
// after applying native evidence. A slow worker cannot stall the owner.
template<class Work, size_t Slots>
class StationQueue
{
public:
  static_assert(Slots > 0);

  bool Offer(std::shared_ptr<const Work> item)
  {
    const auto next = (m_write + 1) % m_slots.size();
    if (!item || next == m_read)
    {
      ++m_drops;
      return false;
    }
    m_slots[m_write] = std::move(item);
    m_write = next;
    return true;
  }

  std::shared_ptr<const Work> Take()
  {
    if (m_read == m_write)
      return {};
    auto item = std::move(m_slots[m_read]);
    m_read = (m_read + 1) % m_slots.size();
    return item;
  }

  size_t Dropped() const { return m_drops; }

private:
  // One extra slot distinguishes a full queue from an empty one
  std::array<std::shared_ptr<const Work>, Slots + 1> m_slots;
  std::atomic<size_t> m_write{}, m_read{}, m_drops{};
};
} // namespace OASIS::TRAIN
