// Copyright (C) 2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "tap_copy.hpp"

#include <cerrno>
#include <cstdlib>
#include <memory>
#include <thread>
#include <vector>

using namespace station;

static void require(bool ok)
{
  if (!ok)
    std::abort();
}

static void packing()
{
  auto image = std::make_unique<Image>();
  for (int stride : {width, width + 32})
    for (int planes : {1, 3})
    {
      auto& e = image->e;
      e.format = int(Format::Bt601Full);
      e.cols = width;
      e.rows = height;
      e.stride = stride;
      e.planes = planes;
      e.offset_u = stride * height;
      e.offset_v = e.offset_u * 5 / 4;
      e.length = e.used = e.offset_u * 3 / 2;
      std::vector<uint8_t> source(e.length, 255);
      size_t n = 0;
      for (int i = 0; i < e.length; ++i)
      {
        int div = i < e.offset_u ? 1 : 2;
        if (i % (stride / div) < width / div)
          source[i] = n++ % 251;
      }
      require(n == bytes && pack(*image, source.data()));
      for (size_t i = 0; i < n; ++i)
        require(image->pixels[i] == i % 251);
      --e.used;
      require(!pack(*image, source.data()));
      ++e.used;
      --e.offset_v;
      require(!pack(*image, source.data()));
    }
}

int main()
{
  packing();
  auto ring = std::make_unique<Ring>();
  ring->generation = 7;
  CopyDiagnostics counts;
  std::vector<uint8_t> pixels(bytes, 42);
  Exposure e{};
  e.sequence = 41;
  int starts = 0, ends = 0;
  int startError = 0, endError = 0;
  auto sync = [&](bool begin)
  {
    if (begin)
    {
      ++starts;
      return startError;
    }
    ++ends;
    return endError;
  };
  auto copy = [&]() { return counts.copy(*ring, e, pixels.data(), sync); };
  auto r = copy();
  require(!r.copied() && !r.dropped && r.generation == 7 && r.ordinal == 1 && r.sequence == 41);
  require(r.has(CopyFault::MissingSensor) && r.has(CopyFault::MissingCompletion) &&
          r.has(CopyFault::MissingExposure) && r.has(CopyFault::MissingFormat));
  require(ring->failed == 1 && starts == 0 && ends == 0);
  e.sensor_ns = e.complete_ns = e.exposure_us = 1;
  e.format = int(Format::Bt601Full);
  startError = EIO;
  r = copy();
  require(r.has(CopyFault::DmaStart) && r.sync_errno == EIO && starts == 1 && ends == 0);
  require(ring->slots[0].state == 0 && ring->failed == 2);
  startError = 0;
  endError = EBADF;
  r = copy();
  require(r.has(CopyFault::InvalidPlanes) && r.has(CopyFault::DmaEnd) && r.sync_errno == EBADF);
  require(ring->failed == 3 && starts == 2 && ends == 1);
  e.cols = e.stride = width;
  e.rows = height;
  e.planes = 1;
  e.offset_u = width * height;
  e.offset_v = e.offset_u * 5 / 4;
  e.length = e.used = bytes;
  r = copy();
  require(r.has(CopyFault::DmaEnd) && !r.has(CopyFault::InvalidPlanes) && ring->failed == 4);
  endError = 0;
  for (auto& slot : ring->slots)
    slot.state.store(3);
  r = copy();
  require(r.dropped && !r.faults && !r.copied() && ring->dropped == 1 && starts == 3);
  auto& slot = ring->slots[0];
  slot.state.store(0);
  require(copy().copied() && slot.state == 2 && slot.image.pixels.back() == 42);
  require(slot.image.e.failed == 4 && slot.image.e.dropped == 1 && slot.image.e.ordinal == 6);
  require(counts.failures(CopyFault::DmaEnd) == 2 && counts.failures(CopyFault::DmaStart) == 1);
  require(counts.failures(CopyFault::InvalidPlanes) == 1 && starts == 4 && ends == 3);
  counts.reset();
  auto reject = [&]()
  {
    for (int i = 0; i < 1000; ++i)
      counts.copy(*ring, Exposure{}, nullptr,
                  [](bool)
                  {
                    std::abort();
                    return 0;
                  });
  };
  std::thread other(reject);
  reject();
  other.join();
  require(ring->failed == 2004 && ring->ordinal == 2006 && ring->dropped == 1);
  require(counts.failures(CopyFault::MissingSensor) == 2000 &&
          counts.failures(CopyFault::DmaEnd) == 0);
}
