// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "electrical.hpp"

#include <cassert>
#include <memory>
#include <thread>

using namespace station::electric;
namespace
{
Packet meter(uint32_t c, int64_t seq, double a = .01, double watts = .02)
{
  Packet p{};
  p.channel = c;
  p.sequence = seq;
  p.gid[0] = c + 1;
  p.generation = 17;
  p.size = 88;
  p.data[1] = 1;
  auto put = [&](size_t offset, auto val) { std::memcpy(&p.data[offset], &val, sizeof val); };
  auto stamp = seq * 33 * ms;
  p.wall = p.taken = p.published = 1000000000 + stamp;
  put(4, uint32_t(1 + stamp / 1000000000));
  put(8, uint32_t(stamp % 1000000000));
  put(12, uint32_t(14));
  std::memcpy(&p.data[16], (c & 1) ? "power_meter_1" : "power_meter_0", 14);
  put(36, .21);
  put(52, a);
  put(68, watts);
  return p;
}
} // namespace
int main()
{
  Join j;
  for (uint32_t i = Raw0; i <= Filter1; ++i)
    assert(!j.accept(meter(i, 1)).fault);
  auto bad = meter(Raw0, 2);
  bad.data[84] = 1;
  assert(j.accept(bad).fault & Alarm);
  assert(j.accept(meter(Raw0, 3)).snapshot.flags & Alarm);
  assert(j.accept(meter(Raw0, 3)).fault & Sequence);
  assert(j.accept(meter(Raw0, 5)).fault & Sequence);
  auto other = meter(Raw0, 6);
  other.gid[1] = 7;
  assert(j.accept(other).fault & Publisher);
  auto change = meter(Raw0, 7);
  change.generation++;
  assert(j.accept(change).fault & Publisher);
  auto invalid = meter(Filter1, 2);
  invalid.size = 15;
  assert(j.accept(invalid).fault & Invalid);
  // Staggered raw and filtered discovery on Station. Channel 2
  // catches up after channel 5 already superseded the second row.
  Join stagger;
  for (int i = 1; i <= 4; ++i)
  {
    assert(!stagger.accept(meter(Raw0, i)).fault);
    assert(!stagger.accept(meter(Raw1, i)).fault);
    assert(!stagger.accept(meter(Filter0, i + 1)).fault);
    auto result = stagger.accept(meter(Filter1, i + 2));
    assert(!result.snapshot.flags);
    assert(result.snapshot.power_ns == (i < 3 ? 0 : 1000000000 + i * 33 * ms));
  }
  assert(stagger.accept(meter(Filter1, 8)).fault & Sequence);
  // Stagger from one startup with 467 ms of history between the
  // earliest raw and last filtered reader. All four have stamp 15.
  Join discovery;
  int next[] = {1, 5, 9, 15};
  for (int round = 0; round < 16; ++round)
  {
    auto backlog = discovery.initial_backlog();
    for (uint32_t c = Raw0; c <= Filter1; ++c)
    {
      if (backlog && !(backlog & (1u << c)))
        continue;
      auto p = meter(c, next[c - Raw0]++);
      p.wall = p.taken = 3000 * ms;
      auto r = discovery.accept(p);
      assert(!r.snapshot.flags);
      if (round < 14)
        assert(!r.snapshot.power_ns);
      else
      {
        assert(r.snapshot.power_ns >= 1000000000 + 15 * 33 * ms);
        assert(r.snapshot.check(p.wall) & Lag);
      }
    }
  }
  assert(!discovery.initial_backlog());
  Join pair;
  pair.accept(meter(Filter0, 1));
  pair.accept(meter(Raw0, 1));
  pair.accept(meter(Raw1, 1));
  pair.accept(meter(Filter1, 1));
  pair.accept(meter(Raw0, 2));
  auto late = meter(Raw1, 2);
  late.data[8]++;
  ++late.wall;
  assert(pair.accept(late).fault & Pairing);
  for (int mode = 0; mode < 2; ++mode)
  {
    Join history;
    for (int k = 1; k <= 30; ++k)
    {
      for (uint32_t c = Raw0; c <= Filter1; ++c)
      {
        auto r = history.accept(meter(c, k, mode ? .01 : .18, mode ? -.08 : 0));
        if (c == Filter1)
          assert(bool(r.snapshot.flags & Alarm) == (mode ? k >= 29 : k >= 15));
      }
    }
  }
  auto x = std::make_unique<Intake>();
  Snapshot s{};
  s.power_ns = s.state_ns = s.uncertainty_ns = s.rail_ns = 1000 * ms;
  x->offer(s);
  assert(!x->inspect(1065 * ms - 1));
  assert(x->inspect(1065 * ms) & Lag);
  // A full discovery burst may not be treated as a usable snapshot
  // until every earlier sample has been checked and consumed.
  for (std::size_t i = 1; i <= Channels * reader_depth; ++i)
  {
    s.version = i;
    x->offer(s);
  }
  assert(x->inspect(1000 * ms) == Lag);
  assert(x->current.version == 32);
  for (std::size_t i = 32; i < Channels * reader_depth; i += 32)
    x->inspect(1000 * ms);
  assert(!x->inspect(1000 * ms));
  assert(x->current.version == Channels * reader_depth);
  for (std::size_t i = 0; i <= Intake::capacity; ++i)
    x->offer(s);
  assert(x->inspect(1000 * ms) & Overflow);
  for (std::size_t i = 0; i < Intake::capacity; i += 32)
    x->inspect(1000 * ms);
  assert(x->inspect(1000 * ms) & Overflow);
  Pipe<Snapshot, 8> pipe;
  std::thread producer(
      [&]
      {
        for (uint64_t i = 1; i <= 20000; ++i)
        {
          s.version = i;
          s.rail_ns = i * 3;
          while (!pipe.offer(s))
            std::this_thread::yield();
        }
      });
  for (uint64_t i = 1; i <= 20000; ++i)
  {
    Snapshot copy{};
    while (!pipe.pop(copy))
      std::this_thread::yield();
    assert(copy.version == i && copy.rail_ns == int64_t(i * 3));
  }
  producer.join();
}
