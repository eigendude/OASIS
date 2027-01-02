// Copyright (C) 2026-2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "supervisor.hpp"
#include "sycc.hpp"

#include <algorithm>
#include <cassert>
#include <memory>
#include <thread>
#include <vector>

#include <sys/socket.h>
#include <unistd.h>
using namespace station;

int main()
{
  {
    int stop[2], commands[2];
    assert(!socketpair(AF_UNIX, SOCK_STREAM, 0, stop));
    assert(!socketpair(AF_UNIX, SOCK_DGRAM, 0, commands));
    assert(station_request(-1, commands[0]) == -1);
    auto start = ns();
    assert(send(commands[1], "x", 1, 0) == 1);
    assert(station_request(stop[0], commands[0]) >= start);
    assert(send(stop[1], "s", 1, 0) == 1);
    assert(station_request(stop[0], commands[0]) == 0);
    char c = 0;
    assert(recv(commands[0], &c, 1, MSG_DONTWAIT) == 1 && c == 'x');
    for (int i = 0; i < 2; ++i)
    {
      close(stop[i]);
      close(commands[i]);
    }
  }
#ifdef __aarch64__
  uint8_t luma[16]{}, cb[8]{}, cr[8]{}, rgb[48]{};
  float rg[16]{};
  for (int u = -128; u < 128; u++)
    for (int v = -128; v < 128; v += 8)
    {
      for (int i = 0; i < 8; i++)
      {
        cb[i] = u + 128;
        cr[i] = v + i + 128;
        luma[i * 2] = uint8_t(17 * u + v + i);
        luma[i * 2 + 1] = uint8_t(11 * v - u - i);
      }
      sycc16(luma, cb, cr, rgb, rg);
      for (int i = 0; i < 16; i++)
      {
        int w = v + i / 2;
        auto ch = [&](int c) { return std::clamp(((256 * luma[i] + 128 + c) >> 8), 0, 255); };
        assert(rgb[3 * i] == ch(454 * u) && rgb[3 * i + 1] == ch(-88 * u - 183 * w) &&
               rgb[3 * i + 2] == ch(359 * w));
        assert(rg[i] == 0.5f * (rgb[3 * i + 1] + rgb[3 * i + 2]));
      }
    }
#endif
  {
    std::vector<uint8_t> source(bytes, 128), output(area * 3);
    for (int i = 0; i < area; ++i)
      source[i] = uint8_t(i);
    assert(!station_bgr(nullptr, bytes, output.data(), area * 3));
    assert(!station_bgr(source.data(), bytes, nullptr, area * 3));
    assert(!station_bgr(source.data(), bytes - 1, output.data(), area * 3));
    assert(!station_bgr(source.data(), bytes, output.data(), area * 3 - 1));
    assert(station_bgr(source.data(), bytes, output.data(), area * 3));
    for (int i = 0; i < area * 3; ++i)
      assert(output[i] == source[i / 3]);
    // A single U,V sample affects exactly the corresponding two-by-two block
    source[area] = 255;
    source[area * 5 / 4] = 0;
    assert(station_bgr(source.data(), bytes, output.data(), area * 3));
    assert(output[0] >= 225 && !output[2] && output[3] >= 226 && !output[5]);
    assert(output[3 * width] == 255 && output[3 * width + 3] == 255);
    assert(output[6] == 2 && output[6 * width] == source[2 * width]);
    Observation a{}, b{};
    assert(station_detect(source.data(), bytes, Format::Bt601Full, &a));
    assert(!station_detect_bgr(source.data(), bytes, nullptr, area * 3, &b));
    assert(station_detect_bgr(source.data(), bytes, output.data(), area * 3, &b));
    assert(!std::memcmp(&a, &b, sizeof a));
  }
  auto image = std::make_unique<Image>();
  auto& h = image->e;
  h.cols = 640;
  h.rows = 480;
  h.stride = 672;
  h.planes = 3;
  h.format = 2;
  h.offset_u = 672 * 480;
  h.offset_v = h.offset_u * 5 / 4;
  h.length = h.used = h.offset_u * 3 / 2;
  std::vector<uint8_t> data(h.length);
  data[672] = 55;
  data[h.offset_u] = 88;
  data[h.offset_v] = 99;
  assert(pack(*image, data.data()));
  assert(image->pixels[640] == 55 && image->pixels[area] == 88 &&
         image->pixels[area * 5 / 4] == 99);
  --h.used;
  assert(!pack(*image, data.data()));
  Observation o{};
  assert(!station_detect(data.data(), bytes - 1, Format::Bt601Full, &o));
  assert(station_detect(data.data(), bytes, Format::Bt601Full, &o) && o.reason == Reason::Grid);
  auto ring = std::make_unique<Ring>();
  int64_t delay = 0;
  // Reproduce the four inversions in the recorded run. The earlier
  // image is still copying when its successor becomes visible.
  for (auto lag : {13713425, 4046574, 860518, 1690019})
  {
    auto first = ring->reserve(), second = ring->reserve();
    assert(first && second);
    first->image.e.sequence = 6329;
    second->image.e.sequence = 6330;
    second->image.e.ready_ns = 1000000;
    second->state = 2;
    assert(!ring->take(6328, 1000000 + lag, delay));
    assert(delay == Ring::reorder_ns - lag && second->state == 2);
    first->state = 2;
    auto x = ring->take(6328, 1000000 + lag, delay);
    assert(x == first);
    first->state = 0;
    auto y = ring->take(6329, 1000000 + lag, delay);
    assert(y == second);
    second->state = 0;
  }
  auto gap = ring->reserve();
  gap->image.e.sequence = 6331;
  gap->image.e.ready_ns = 1000000;
  gap->state = 2;
  auto late = ring->take(6329, 1000000 + Ring::reorder_ns, delay);
  assert(late == gap);
  gap->state = 0;
  for (int i = 0; i < 4; i++)
  {
    auto p = ring->reserve();
    assert(p);
    p->image.e.sequence = p->image.e.ordinal = i;
    p->state = 2;
  }
  assert(!ring->reserve() && ring->dropped == 1);
  for (int i = 0; i < 4; i++)
  {
    auto p = ring->take(i - 1, ns(), delay);
    assert(p && p->image.e.ordinal == i);
    p->state = 0;
  }
  std::thread producer(
      [&]
      {
        for (int i = 0; i < 20000; i++)
        {
          Slot* p;
          while (!(p = ring->reserve()))
            std::this_thread::yield();
          p->image.e.sequence = p->image.e.ordinal = i;
          p->image.pixels[0] = i % 256;
          p->state = 2;
        }
      });
  std::vector<bool> seen(20000);
  for (int i = 0; i < 20000; i++)
  {
    Slot* p;
    while (!(p = ring->take(i - 1, ns(), delay)))
      std::this_thread::yield();
    auto id = p->image.e.ordinal;
    assert(id >= 0 && id < 20000 && !seen[id] && p->image.pixels[0] == id % 256);
    seen[id] = true;
    p->state = 0;
  }
  producer.join();
  constexpr auto t = 1000 * ms;
  assert(station_renew(0, t, t + 100 * ms - 1) && !station_renew(0, t, t + 100 * ms));
  assert(!station_renew(t, t + 240 * ms, t + 250 * ms) && !station_renew(t, t, t));
  Event e{1, Open, 1, t, 2, 3, 4, t + 1000 * ms, t, t, t, t, 1, 1, 0, 0};
  Supervisor plan;
  plan.step(e, t);
  Prediction p{2, 3, 4, 1, t, t, t, t + 10 * ms};
  assert(plan.predict(p, t) && plan.deadline() == t + 10 * ms);
  p.revision++;
  p.cut = t + 11 * ms;
  assert(!plan.predict(p, t) && plan.deadline() == t + 10 * ms);
  p.cut = t + 5 * ms;
  p.owner++;
  assert(!plan.predict(p, t));
  p.owner--;
  assert(plan.predict(p, t) && !plan.predict(p, t));
  auto protective = plan;
  plan.check(t + 5 * ms);
  assert(plan.state == Cancelled && plan.issued == t);
  Event b{};
  b.kind = Stop;
  protective.step(b, t + 5 * ms);
  assert(protective.state == Operator);
  Supervisor ok;
  ok.step(e, t);
  assert(ok.state == Tracking);
  e.kind = Renew;
  e.sent += 30 * ms;
  auto test = [&](Event x, int64_t expected)
  {
    auto s = ok;
    s.step(x, t + 31 * ms);
    assert(s.state == expected);
    x = e;
    s.step(x, t + 32 * ms);
    if (expected != Tracking)
      assert(s.state == expected);
  };
  test(e, Tracking);
  auto a = e;
  a.owner++;
  test(a, Identity);
  a = e;
  a.reservation++;
  test(a, Identity);
  a = e;
  a.generation++;
  test(a, Identity);
  a = e;
  a.verified = 0;
  test(a, Source);
  a = e;
  a.flags = 1;
  test(a, Source);
  a = e;
  a.sequence = 3;
  test(a, Gap);
  a = e;
  a.sent = t;
  test(a, Late);
  a = e;
  a.kind = Stop;
  test(a, Operator);
  a.kind = Withdraw;
  test(a, Cancelled);
  a = e;
  a.adc--;
  test(a, Stale);
  a = e;
  a.kind = Optical;
  a.position_nm = 150000000;
  test(a, Tracking);
  a.verified = 0;
  test(a, Missing);
  a.verified = 1;
  ok.step(a, t + 31 * ms);
  ok.step(a, t + 32 * ms);
  assert(ok.state == Gap);
}
