// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace station::electric
{
constexpr int64_t ms = 1000000;
enum Channel : uint32_t
{
  Analog,
  Timer,
  Raw0,
  Raw1,
  Filter0,
  Filter1,
  Conductor,
  Uncertainty,
  Channels
};
constexpr std::size_t reader_depth = 64;
enum Issue : uint32_t
{
  Invalid = 1,
  Sequence = 2,
  Publisher = 4,
  Alarm = 8,
  Pairing = 16,
  Lag = 32,
  Overflow = 64,
  Clock = 128,
  Startup = 256,
  NotZero = 512,
  Graph = 1024,
  Archive = 2048
};
constexpr std::size_t max_payload = 512;
struct Packet
{
  int64_t generation, sequence, reception, published, received, wall, taken, notified, begin;
  uint32_t channel, size;
  std::array<uint8_t, 32> gid;
  std::array<uint8_t, max_payload> data;
};
struct Feeder
{
  double v, var_v, a, var_a, w, var_w;
};
struct Power
{
  std::array<Feeder, 4> meters;
};
struct Rail
{
  std::array<uint32_t, 22> raw;
  double supply, blue, green, volts;
  int32_t programmed;
  bool reverse, watchdog;
};
struct Snapshot
{
  uint64_t version;
  int64_t generation, ready, rail_ns, power_ns, state_ns, uncertainty_ns;
  std::array<int64_t, Channels> sequence, source;
  Rail rail;
  Power pair;
  uint32_t flags;
  uint32_t check(int64_t unix_ns) const;
};
struct Result
{
  Snapshot snapshot;
  uint32_t fault;
  int64_t source;
};
struct AnalogBatch
{
  double supply, blue, green, blue_fraction, green_fraction;
};
struct Pending
{
  int64_t stamp;
  uint32_t mask;
  Rail rail;
  AnalogBatch adc;
  Power feed;
  uint64_t epoch, scan;
};
// One acquisition writer. A session cannot clear a latched issue.
// Only the copies in the two bounded queues cross thread boundaries.
class Join
{
  Snapshot state{};
  uint64_t epoch = 0;
  std::array<uint64_t, Channels> scans{};
  std::array<std::array<uint8_t, 32>, Channels> ids{};
  std::array<Pending, 16> rail{}, power{};
  int64_t clock_offset = 0;
  std::array<int64_t, Channels> first{};
  struct Aggregate
  {
    int64_t stamp;
    double amps, watts;
  };
  std::array<Aggregate, 64> history{};
  size_t oldest = 0, count = 0;
  uint32_t aggregate(int64_t t, const Power& power);
  uint32_t reference = 0;
  bool idle;
  uint32_t merge(Pending& part, int64_t stamp, uint32_t channel);

public:
  // Nonzero readback is always anomalous in a live, unpowered session.
  explicit Join(bool verify_zero = true) : idle(verify_zero) {}
  Result accept(const Packet&);
  // At discovery a fast branch may start hundreds of ms ahead of the
  // other readers. Drain queued histories up to the first common stamp
  // before taking more from that branch. This changes only read order.
  // No incomplete pair is usable, even during discovery.
  uint32_t initial_backlog() const
  {
    uint32_t mask = 0;
    auto group = [&](uint32_t begin, uint32_t end)
    {
      int64_t start = 0;
      for (auto i = begin; i < end; ++i)
      {
        if (!first[i])
          return;
        if (first[i] > start)
          start = first[i];
      }
      for (auto i = begin; i < end; ++i)
        if (state.source[i] < start)
          mask |= 1u << i;
    };
    if (!state.rail_ns)
      group(Analog, Timer + 1);
    if (!state.power_ns)
      group(Raw0, Filter1 + 1);
    return mask;
  }
};
template<class T, size_t Capacity>
class Pipe
{
  static_assert(Capacity > 0 && std::is_trivially_copyable_v<T>);
  static_assert(std::atomic<uint64_t>::is_always_lock_free);
  std::array<T, Capacity> slots{};
  alignas(64) std::atomic<uint64_t> tail{0};
  alignas(64) std::atomic<uint64_t> head{0};

public:
  // SPSC, no overwrite or allocation. Release the slot only after the copy.
  bool offer(const T& x)
  {
    auto k = tail.load(std::memory_order_relaxed);
    if (k - head.load(std::memory_order_acquire) >= Capacity)
      return false;
    slots[k % Capacity] = x;
    tail.store(k + 1, std::memory_order_release);
    return true;
  }
  bool pop(T& x)
  {
    auto k = head.load(std::memory_order_relaxed);
    if (k == tail.load(std::memory_order_acquire))
      return false;
    x = slots[k % Capacity];
    head.store(k + 1, std::memory_order_release);
    return true;
  }
  bool empty() const { return head.load() == tail.load(); }
};
struct Intake
{
  // Discovery can release a full history from each DDS reader in one
  // burst. Reserve that prefix plus the normal queue. The per-call work
  // limit and rejection of undrained, late or faulted inputs still apply.
  static constexpr std::size_t capacity = Channels * reader_depth + 128;
  Pipe<Snapshot, capacity> queue;
  std::atomic<uint32_t> fault{0};
  Snapshot current{};
  Pipe<std::array<int64_t, 11>, 4096> queries;
  void trace(const std::array<int64_t, 11>& row)
  {
    if (!queries.offer(row))
      fault.fetch_or(Archive);
  }
  void offer(const Snapshot& s)
  {
    if (s.flags)
      fault.fetch_or(s.flags);
    if (!queue.offer(s))
      fault.fetch_or(Overflow);
  }
  // One consumer. Every result carries all earlier faults, even across
  // many requests. Refuse an incomplete prefix if a backlog persists.
  uint32_t inspect(int64_t wall)
  {
    for (int i = 0; i < 32 && queue.pop(current); ++i)
    {
    }
    return current.check(wall) | fault.load() | (queue.empty() ? 0u : uint32_t(Lag));
  }
};
} // namespace station::electric
