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
#include <future>
#include <mutex>
#include <thread>
#include <utility>

namespace OASIS
{
// One in-flight exposure, no waiting queue. Backpressure reaches the
// producer's freshest-due selection. Drain upstream before downstream.
class RenderStage
{
public:
  explicit RenderStage(std::function<void(const std::exception&)> failed)
    : m_failed(std::move(failed)), m_worker([this] { Run(); })
  {
  }
  ~RenderStage()
  {
    {
      std::lock_guard lock(m_mutex);
      m_stopping = true;
    }
    m_ready.notify_all();
    m_worker.join();
  }
  template<class F>
  void Submit(F&& work)
  {
    std::unique_lock lock(m_mutex);
    m_ready.wait(lock, [this] { return !m_busy; });
    m_work = std::packaged_task<void()>(std::forward<F>(work));
    m_busy = true;
    m_ready.notify_all();
  }

private:
  void Run()
  {
    std::unique_lock lock(m_mutex);
    while (true)
    {
      m_ready.wait(lock, [this] { return m_busy || m_stopping; });
      if (!m_busy)
        return;
      {
        auto work = std::move(m_work);
        lock.unlock();
        work();
        try
        {
          work.get_future().get();
        }
        catch (const std::exception& e)
        {
          m_failed(e);
        }
      }
      lock.lock();
      m_busy = false;
      m_ready.notify_all();
    }
  }
  std::function<void(const std::exception&)> m_failed;
  std::mutex m_mutex;
  std::condition_variable m_ready;
  bool m_busy{}, m_stopping{};
  std::packaged_task<void()> m_work;
  std::thread m_worker;
};
} // namespace OASIS
