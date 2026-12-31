// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "../../reader.hpp"
#include "../travel.hpp"

namespace station::travel
{
// One optical producer, one independent analysis thread. The consumer can
// wait for evidence without owning any image, DMA buffer or ring slot.
class Pipeline
{
public:
  explicit Pipeline(bool enabled) : tracking(enabled) {}
  // Producer only. Any overrun invalidates even an in-flight result.
  bool offer(const Image& image, const Record& row) noexcept;
  void retire() noexcept { revision.store(0); }
  // Consumer only. Match the registration monitor to this exact record.
  // Never pass a positive handle until the independent checks have passed.
  bool take(Record& record) noexcept;
  std::optional<Motion> complete(int64_t held, int64_t expires, int64_t now);
  bool current() const noexcept { return active.version && active.version == revision.load(); }
  // Called after an IPC drop, expiry or a monitor exception
  void interrupt() noexcept;
  // Producer-side diagnostics, read after stopping the producer
  int64_t drops = 0, copied = 0;

private:
  struct Entry
  {
    Record record;
    std::optional<Sample> patch;
    int64_t version;
  };
  const bool tracking;
  static_assert(std::atomic<bool>::is_always_lock_free);
  std::atomic<bool> ready{false};
  std::atomic<int64_t> revision{1};
  Entry pending{}, active{};
  Tracker tracker;
  bool busy = false;
  int64_t used = 0, expiry = 0;
};
} // namespace station::travel
