// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "pipeline.hpp"

#include <limits>
#include <utility>

namespace station::travel
{
bool Pipeline::offer(const Image& image, const Record& row) noexcept
{
  auto v = revision.load();
  if (!v)
    return false;
  if (ready.load(std::memory_order_acquire))
  {
    ++drops;
    revision.compare_exchange_strong(v, v == std::numeric_limits<int64_t>::max() ? 0 : v + 1);
    return false;
  }
  pending.record = row;
  pending.version = v;
  pending.patch.reset();
  if (tracking && !row.send_error && !std::memcmp(&image.e, &row.e, sizeof(Exposure)))
  {
    // Crop eligibility alone is not a stationary lock. Erase the temporary
    // handle before exposing the patch to the consumer.
    pending.patch = crop(image, row.o, 1);
    if (pending.patch)
    {
      pending.patch->lock = 0;
      copied += pending.patch->luma.size();
    }
  }
  ready.store(true, std::memory_order_release);
  return true;
}

bool Pipeline::take(Record& record) noexcept
{
  if (busy || !ready.load(std::memory_order_acquire))
    return false;
  active = pending;
  ready.store(false, std::memory_order_release);
  record = active.record;
  busy = true;
  return true;
}

void Pipeline::interrupt() noexcept
{
  busy = false;
  used = expiry = 0;
  tracker = {};
}

std::optional<Motion> Pipeline::complete(int64_t held, int64_t expires, int64_t now)
{
  if (!std::exchange(busy, false) || !current() || !active.patch || held <= 0 ||
      now < active.record.e.header_ns || now >= expires || active.record.e.frame_us <= 0)
  {
    interrupt();
    return {};
  }
  if (used != active.version || expiry <= now)
    tracker = {};
  expiry = expires;
  used = active.version;
  active.patch->lock = held;
  auto m = tracker.update(active.patch);
  if (!current())
  {
    interrupt();
    return {};
  }
  return m;
}
} // namespace station::travel
