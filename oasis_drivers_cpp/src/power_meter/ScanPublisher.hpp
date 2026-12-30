/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <condition_variable>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>

namespace OASIS::PowerMeter
{
// One writer in acquisition order. Keep at most one pending scan while
// middleware publishes its predecessor. Never discard or restamp a fault.
class ScanPublisher
{
public:
  ScanPublisher() : m_worker([this]() { Run(); }) {}

  ~ScanPublisher()
  {
    {
      std::lock_guard lock(m_mutex);
      m_stopping = true;
    }
    m_changed.notify_one();
    m_worker.join();
  }

  //! For an independent optional consumer only. Never wait on its queue.
  [[nodiscard]] bool TrySubmit(std::function<void()> publish)
  {
    std::unique_lock lock(m_mutex, std::try_to_lock);
    if (!lock || m_stopping || m_pending || m_error)
      return false;
    m_pending = std::move(publish);
    lock.unlock();
    m_changed.notify_one();
    return true;
  }

  void Submit(std::function<void()> publish)
  {
    std::unique_lock lock(m_mutex);
    // Sustained backpressure must remain visible to live freshness checks
    m_changed.wait(lock, [this]() { return !m_pending || m_error; });
    if (m_error)
      std::rethrow_exception(m_error);
    m_pending = std::move(publish);
    lock.unlock();
    m_changed.notify_one();
  }

private:
  void Run()
  {
    for (;;)
    {
      std::unique_lock lock(m_mutex);
      m_changed.wait(lock, [this]() { return m_pending || m_stopping; });
      if (!m_pending)
        return;
      auto publish = std::exchange(m_pending, nullptr);
      lock.unlock();
      m_changed.notify_one();
      try
      {
        publish();
      }
      catch (...)
      {
        std::lock_guard guard(m_mutex);
        m_error = std::current_exception();
        m_changed.notify_one();
        return;
      }
    }
  }

  std::mutex m_mutex;
  std::condition_variable m_changed;
  std::function<void()> m_pending;
  std::exception_ptr m_error;
  bool m_stopping{false};
  std::thread m_worker;
};
} // namespace OASIS::PowerMeter
