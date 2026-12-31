// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "reader_bridge.hpp"

#include <cstdlib>
#include <future>
namespace
{
using namespace station;
struct TestSlot
{
  Image image{};
  std::atomic<int> state{3};
  std::promise<int> received;
};
struct TestReader
{
  template<class F>
  void process(const Image& im, int64_t, const Ring*, F after)
  {
    Record r{};
    r.e = im.e;
    after(im, r);
  }
};
} // namespace
int main()
{
  using namespace station::optional;
  TestSlot slot;
  TestReader reader;
  auto& e = slot.image.e;
  e.version = e.sensor_ns = e.header_ns = e.exposure_us = 1;
  e.cols = 640;
  e.rows = 480;
  e.format = int(Format::Bt601Full);
  slot.image.pixels[240 * 640] = 61;
  auto result = slot.received.get_future();
  Attachment tap(&slot,
                 [](void* ptr, void*, const Byte* frame)
                 {
                   auto& s = *static_cast<TestSlot*>(ptr);
                   if (s.state != 0)
                     std::abort();
                   s.received.set_value(frame[256 + 240 * 640]);
                 });
  Binding bound{tap, 235,
                [](const Exposure&) noexcept -> ::Tick { return Attachment::now() + 1000000000; }};
  submit(reader, slot, 1, nullptr, bound);
  slot.image.pixels.fill(0);
  if (result.wait_for(std::chrono::seconds(1)) != std::future_status::ready || result.get() != 61)
    std::abort();
}
