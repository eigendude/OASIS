// Copyright (C) 2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "tap_copy.hpp"

namespace station
{
struct ReaderStart
{
  int64_t pid = 0, ready_ns = 0;
};

// Sidecar only. The frame ring and the optical reader retain the v1 ABI.
// A reader must bracket its snapshot with the same positive ordinal.
// Never wait for the supervisor, another writer, or a reader.
struct alignas(64) CopyAttempt
{
  std::atomic<int64_t> ordinal{0};
  int64_t faults, sync_errno, dropped, recorded_ns;
  ReaderStart start;
  int64_t reader;
  Exposure input;
  FrameStatus status;

  bool publish(const Exposure& e,
               const CopyResult& result,
               int64_t previous,
               ReaderStart initial,
               int64_t current)
  {
    if (previous < 0 || previous >= result.ordinal ||
        !ordinal.compare_exchange_strong(previous, -result.ordinal))
      return false;
    input = e; // original metadata, including missing fields
    status = result.status;
    start = initial;
    reader = current;
    faults = result.faults;
    sync_errno = result.sync_errno;
    dropped = result.dropped;
    recorded_ns = ns();
    ordinal.store(result.ordinal);
    return true;
  }
};
static_assert(sizeof(CopyAttempt) == 384 && std::atomic<int64_t>::is_always_lock_free);

struct CopyProof
{
  static constexpr int64_t magic = 0x335246505349414f;
  // Cover more than the entire 30 s startup window at the Station rate.
  static constexpr int64_t capacity = 1024;
  std::atomic<int64_t> version{0};
  int64_t generation, pid;
  std::atomic<int64_t> closed{0}, conflicts{0};
  int64_t length, device, inode;
  CopyAttempt firstFailure;
  // Pin the bounded prefix and first usable exposure even after wrap.
  static constexpr int64_t pinned = maxStartup + 1;
  std::array<CopyAttempt, pinned + capacity> attempts;
  static constexpr int64_t index(int64_t ordinal)
  {
    return ordinal <= pinned ? ordinal - 1 : pinned + (ordinal - pinned - 1) % capacity;
  }

  void identify(int64_t start, int64_t producer, int64_t dev, int64_t ino)
  {
    generation = start;
    pid = producer;
    length = capacity;
    device = dev;
    inode = ino;
    version.store(magic);
  }

  void record(const Exposure& e,
              const CopyResult& result,
              ReaderStart initial = {},
              int64_t reader = 0)
  {
    if (generation != result.generation || result.ordinal <= 0 || result.sequence != e.sequence)
    {
      ++conflicts;
      return;
    }
    if (result.faults || result.dropped)
      firstFailure.publish(e, result, 0, initial, reader);
    auto& entry = attempts[index(result.ordinal)];
    if (!entry.publish(e, result, entry.ordinal.load(), initial, reader))
      ++conflicts;
  }
};
static_assert(sizeof(CopyProof) ==
              64 + (1 + CopyProof::pinned + CopyProof::capacity) * sizeof(CopyAttempt));
} // namespace station
