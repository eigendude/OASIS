// Copyright (C) 2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "planes.hpp"

#include <unistd.h>

namespace station
{
// Independent of the shared Ring ABI. More than one cause can apply per failed exposure.
enum class CopyFault : unsigned
{
  MissingSensor,
  MissingCompletion,
  MissingExposure,
  MissingFormat,
  DmaStart,
  InvalidPlanes,
  DmaEnd,
  InvalidStatus,
  Count
};

// CameraNode checks these wire values against the libcamera headers.
enum class FrameStatus : int64_t
{
  Success,
  Error,
  Cancelled,
  Startup
};
inline constexpr int64_t maxStartup = 6;

struct CopyResult
{
  int64_t generation, ordinal, sequence;
  unsigned faults = 0;
  int sync_errno = 0;
  bool dropped = false;
  FrameStatus status = FrameStatus::Success;
  bool discarded() const { return status == FrameStatus::Startup && !faults && !dropped; }
  bool copied() const { return status == FrameStatus::Success && !faults && !dropped; }
  bool has(CopyFault cause) const { return (faults & (1u << unsigned(cause))) != 0; }
};

// One set of counters per open ring. Diagnostic reads never participate in admission.
class CopyDiagnostics
{
  std::atomic<int64_t> startup{0};
  std::array<std::atomic<int64_t>, unsigned(CopyFault::Count)> counts{};

public:
  void reset()
  {
    startup.store(0);
    for (auto& count : counts)
      count.store(0, std::memory_order_relaxed);
  }
  int64_t failures(CopyFault cause) const
  {
    return counts.at(unsigned(cause)).load(std::memory_order_relaxed);
  }

  // Sync returns zero or errno. As in Tap, finish every started DMA read, even on bad packing.
  template<typename Sync>
  CopyResult copy(Ring& ring,
                  Exposure e,
                  const void* data,
                  Sync sync,
                  FrameStatus status = FrameStatus::Success)
  {
    e.ordinal = ++ring.ordinal;
    CopyResult result{ring.generation, e.ordinal, e.sequence};
    result.status = status;
    auto fault = [&](CopyFault cause)
    {
      counts[unsigned(cause)].fetch_add(1, std::memory_order_relaxed);
      result.faults |= 1u << unsigned(cause);
    };
    if (!e.sensor_ns)
      fault(CopyFault::MissingSensor);
    if (!e.complete_ns)
      fault(CopyFault::MissingCompletion);
    if (!e.exposure_us)
      fault(CopyFault::MissingExposure);
    if (!e.format)
      fault(CopyFault::MissingFormat);
    if (status != FrameStatus::Success)
    {
      // No DMA, notification or pixel evidence for explicit sensor startup.
      // Keep the raw ordinal. Never infer startup from index or failed format.
      if (status == FrameStatus::Startup && e.format && !validLayout(e))
        fault(CopyFault::InvalidPlanes);
      auto previous = e.ordinal - 1;
      if (status == FrameStatus::Startup && !result.faults && e.ordinal <= maxStartup &&
          e.sequence == previous && e.request == previous && e.frame_ns == e.sensor_ns &&
          e.sensor_ns > 0 && e.header_ns > 0 && e.sensor_ns <= e.complete_ns &&
          e.complete_ns <= e.available_ns && e.exposure_us > 0 && e.exposure_us <= e.frame_us &&
          startup.compare_exchange_strong(previous, e.ordinal))
        return result;
      fault(CopyFault::InvalidStatus);
    }
    if (result.faults)
    {
      ++ring.failed;
      return result;
    }
    Slot* slot = ring.reserve();
    if (!slot)
    {
      result.dropped = true;
      return result;
    }
    e.version = 1;
    e.generation = ring.generation;
    e.pid = getpid();
    auto start = ns(CLOCK_THREAD_CPUTIME_ID);
    slot->image.e = e;
    result.sync_errno = sync(true);
    if (result.sync_errno)
      fault(CopyFault::DmaStart);
    else
    {
      if (!pack(slot->image, static_cast<const uint8_t*>(data)))
        fault(CopyFault::InvalidPlanes);
      result.sync_errno = sync(false);
      if (result.sync_errno)
        fault(CopyFault::DmaEnd);
    }
    if (result.faults)
    {
      ++ring.failed;
      slot->state.store(0);
      return result;
    }
    auto& out = slot->image.e;
    out.dropped = ring.dropped.load();
    out.failed = ring.failed.load();
    out.copy_cpu_ns = ns(CLOCK_THREAD_CPUTIME_ID) - start;
    out.ready_ns = ns();
    slot->state.store(2);
    return result;
  }
};
} // namespace station
