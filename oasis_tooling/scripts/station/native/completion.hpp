// Copyright (C) 2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>

namespace station
{
// One per libcamera request. The worker alone requeues the request, after
// consuming its callback. Request::status() alone is never a completion.
class RequestCompletion
{
  std::mutex mutex;
  std::condition_variable wake;
  std::optional<int64_t> pending;
  bool stopped = false;

public:
  void signal(int64_t stamp)
  {
    std::lock_guard lock(mutex);
    if (!stopped)
    {
      // Preserve zero as missing metadata for the tap. Conflicting
      // notifications for one outstanding request also fail closed.
      pending = pending ? 0 : stamp;
      wake.notify_one();
    }
  }

  std::optional<int64_t> take()
  {
    std::unique_lock lock(mutex);
    wake.wait(lock, [this] { return stopped || pending.has_value(); });
    if (stopped)
      return std::nullopt;
    const auto stamp = pending;
    pending.reset();
    return stamp;
  }

  void stop()
  {
    std::lock_guard lock(mutex);
    stopped = true;
    wake.notify_all();
  }
};
} // namespace station
