// Copyright (C) 2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "completion.hpp"
#include "tap_copy.hpp"

#include <chrono>
#include <cstdlib>
#include <future>
#include <memory>
#include <vector>

using namespace std::chrono_literals;

static void require(bool ok)
{
  if (!ok)
    std::abort();
}

// Exercise the existing tap through request reuse. Real missing metadata
// still increments failed exactly once. Never repair it from a prior slot.
static void tap()
{
  using namespace station;
  auto ring = std::make_unique<Ring>();
  ring->generation = 8;
  std::vector<uint8_t> pixels(bytes, 127);
  Exposure e{};
  e.cols = e.stride = width;
  e.rows = height;
  e.planes = 1;
  e.offset_u = width * height;
  e.offset_v = e.offset_u * 5 / 4;
  e.length = e.used = bytes;
  e.exposure_us = 7996;
  e.format = int(Format::Bt601Full);
  CopyDiagnostics diagnostics;
  RequestCompletion gate;
  for (int i = 1; i <= 90; ++i)
  {
    e.sequence = e.request = i;
    e.sensor_ns = i * 33333333LL;
    e.header_ns = 1000000000000LL + e.sensor_ns;
    int64_t callback = i == 45 ? 0 : e.sensor_ns + 42000000;
    gate.signal(callback);
    e.complete_ns = gate.take().value();
    const auto result = diagnostics.copy(*ring, e, pixels.data(), [](bool) { return 0; });
    auto& slot = ring->slots.front();
    if (!callback)
    {
      require(result.has(CopyFault::MissingCompletion) && !result.copied() && slot.state == 0);
      continue;
    }
    require(result.copied() && slot.state == 2);
    const auto& got = slot.image.e;
    require(got.complete_ns == callback && got.header_ns == e.header_ns && got.sequence == i &&
            got.ordinal == i && got.sensor_ns == e.sensor_ns && got.generation == 8 &&
            got.failed == (i > 45));
    slot.state.store(0);
  }
  require(ring->ordinal == 90 && ring->failed == 1 && ring->dropped == 0);
}

int main()
{
  tap();
  station::RequestCompletion first, second;
  // A queued callback before the processing thread starts is not lost.
  first.signal(11);
  require(first.take() == 11);

  // The driver may report RequestComplete before dispatching its callback.
  // Withhold it beyond the old 100 ms timeout, including a different
  // request's callback. Neither may authorize the waiting request.
  std::promise<void> waiting;
  auto held = std::async(std::launch::async,
                         [&]
                         {
                           waiting.set_value();
                           return first.take();
                         });
  waiting.get_future().get();
  second.signal(12);
  require(second.take() == 12);
  require(held.wait_for(150ms) == std::future_status::timeout);
  first.signal(13);
  require(held.get() == 13);
  first.signal(0);
  require(first.take() == 0);
  first.signal(14);
  first.signal(15);
  require(first.take() == 0);
  first.signal(16);
  require(first.take() == 16);

  // Stop wins over a queued completion, a blocked wait or a late callback.
  auto idle = std::async(std::launch::async, [&] { return second.take(); });
  require(idle.wait_for(5ms) == std::future_status::timeout);
  second.stop();
  require(!idle.get());
  first.signal(17);
  first.stop();
  require(!first.take());
  first.signal(18);
  first.stop();
  require(!first.take());
}
