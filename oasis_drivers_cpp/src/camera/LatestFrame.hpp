/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <condition_variable>
#include <memory>
#include <mutex>
#include <utility>

namespace OASIS::Camera
{
// Single-consumer mailbox. Replacing or flushing a sample releases ownership
template<class T>
class LatestFrame
{
public:
  bool Put(std::shared_ptr<const T> frame) { return static_cast<bool>(Exchange(std::move(frame))); }
  // Destroy displaced samples outside the lock and retain their identity
  std::shared_ptr<const T> Exchange(std::shared_ptr<const T> frame)
  {
    std::lock_guard lock(m_mutex);
    if (m_closed)
      return {};
    auto replaced = std::exchange(m_pending, std::move(frame));
    m_ready.notify_one();
    return replaced;
  }
  std::shared_ptr<const T> Take()
  {
    std::unique_lock lock(m_mutex);
    m_ready.wait(lock, [this] { return m_closed || m_pending; });
    return std::exchange(m_pending, {});
  }
  void Flush()
  {
    std::lock_guard lock(m_mutex);
    m_pending.reset();
  }
  void Close()
  {
    std::lock_guard lock(m_mutex);
    m_closed = true;
    m_pending.reset();
    m_ready.notify_all();
  }

private:
  std::mutex m_mutex;
  std::condition_variable m_ready;
  std::shared_ptr<const T> m_pending;
  bool m_closed{};
};
} // namespace OASIS::Camera
