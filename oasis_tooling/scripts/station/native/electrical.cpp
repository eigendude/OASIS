// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "electrical.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string_view>

namespace station::electric
{
namespace
{
#include "meter_inventory.inc"

// Station emits little-endian XCDR1. Reject any different layout. Never
// allocate from a wire length. Alignment starts after encapsulation.
struct Cdr
{
  const Packet& p;
  uint32_t pos = 4;
  bool good;
  explicit Cdr(const Packet& sample)
    : p(sample),
      good(p.size >= 4 && p.size <= max_payload && p.data[0] == 0 && p.data[1] == 1 &&
           p.data[2] == 0 && p.data[3] <= 3)
  {
  }
  template<class T>
  T get()
  {
    static_assert(sizeof(T) <= 8);
    pos += (sizeof(T) - (pos - 4) % sizeof(T)) % sizeof(T);
    T x{};
    if (!good || pos + sizeof(T) > p.size)
    {
      good = false;
      return x;
    }
    std::memcpy(&x, p.data.data() + pos, sizeof x);
    pos += sizeof x;
    return x;
  }
  std::string_view text()
  {
    auto n = get<uint32_t>();
    if (!good || !n || n > p.size - pos || p.data[pos + n - 1])
    {
      good = false;
      return {};
    }
    pos += n;
    return {reinterpret_cast<const char*>(p.data.data() + pos - n), n - 1};
  }
  int64_t stamp()
  {
    auto sec = get<int32_t>();
    auto frac = get<uint32_t>();
    if (sec <= 0 || frac >= 1000000000)
      good = false;
    return int64_t(sec) * 1000000000 + frac;
  }
  bool end() const { return good && pos <= p.size && p.size - pos <= 3; }
};
bool valid_moment(const uint32_t* v, int64_t ss)
{
  int64_t total = v[0], lo = v[1], hi = v[2];
  if (lo > hi || hi >= 1023 || total < 9 * lo + hi || total > lo + 9 * hi || v[3] < 1100 ||
      v[3] > 1300)
    return false;
  if (lo == hi)
    return ss == 10 * lo * lo;
  int64_t rest = total - lo - hi, m = rest / 8, n = rest % 8, num = (rest - 8 * lo) / (hi - lo),
          tail = (rest - 8 * lo) % (hi - lo);
  int64_t sum = ss - lo * lo - hi * hi;
  return (total - ss) % 2 == 0 && sum >= (8 - n) * m * m + n * (m + 1) * (m + 1) &&
         sum <= num * hi * hi + (8 - num) * lo * lo + tail * (2 * lo + tail);
}
bool timer(Cdr& in, Rail& rail, int64_t& stamp)
{
  if (in.get<uint32_t>() || in.get<uint32_t>() || in.get<uint32_t>() != 22)
    return false;
  auto& r = rail.raw;
  for (auto& v : r)
    v = in.get<uint32_t>();
  stamp = int64_t(r[0]) * 1000000000 + int64_t(r[1]) * 1000;
  if (!in.end() || r[0] > INT32_MAX || r[2] > INT32_MAX || r[1] >= 1000000 || r[3] >= 1000000 ||
      int64_t(r[2]) * 1000000000 + int64_t(r[3]) * 1000 < stamp || r[7] != 10 || r[19] != 2 ||
      r[5] < 1100 || r[5] >= r[6] || r[6] > 10000 || r[5] < r[14] || r[6] - r[5] < r[18] ||
      r[8] < 1023. / 5.5 || r[8] > 272 || !valid_moment(&r[11], r[20]) ||
      !valid_moment(&r[15], r[21]))
    return false;
  uint32_t flags = r[9] >> 8, ocr = r[9] & 255;
  bool pwm = flags & 8;
  if ((flags & ~0x78u) != 3 || (r[10] >> 8) != (pwm ? 0x23u : 3u) || (r[10] & 255) != ocr ||
      (pwm && (!ocr || ocr == 255)))
    return false;
  int duty = pwm ? int(ocr) : (flags & 32) ? 255 : 0;
  rail.reverse = flags & 16;
  rail.watchdog = flags & 64;
  rail.programmed = rail.reverse ? -duty : duty;
  return rail.watchdog == bool(duty);
}
bool analog(Cdr& in, AnalogBatch& out, int64_t stamp)
{
  auto count = in.get<uint32_t>();
  if (count < 3 || count > 8)
    return false;
  uint32_t mask = 0;
  for (uint32_t i = 0; i < count; ++i)
  {
    if (in.stamp() != stamp)
      return false;
    in.text();
    auto pin = in.get<uint32_t>();
    double ref = in.get<double>(), v = in.get<double>();
    if (!in.good || pin > 7 || (mask & (1u << pin)))
      return false;
    mask |= 1u << pin;
    if (pin != 0 && pin != 3 && pin != 4)
      continue;
    if (!(ref > 0 && std::isfinite(ref) && v >= 0 && v < 1))
      return false;
    if (!pin)
      out.supply = v * ref * (26.62 + 9.83) / 9.83 * 0.9781;
    if (pin == 3)
    {
      out.blue = v * ref * (17.80 + 9.84) / 9.84 * 0.9825;
      out.blue_fraction = v;
    }
    if (pin == 4)
    {
      out.green = v * ref * (17.78 + 9.89) / 9.89 * 0.9825;
      out.green_fraction = v;
    }
  }
  return (mask & 25) == 25 && in.end() && out.supply >= 10.8 && out.supply <= 13.2;
}
uint32_t decode(const Packet& p, Pending& part)
{
  Cdr in(p);
  auto ch = p.channel;
  if (ch == Timer)
    return timer(in, part.rail, part.stamp) ? 0u : uint32_t(Invalid);
  part.stamp = in.stamp();
  auto name = in.text();
  if (ch == Analog)
    return analog(in, part.adc, part.stamp) ? 0u : uint32_t(Invalid);
  if (ch <= Filter1)
  {
    const auto contract = in.get<uint32_t>();
    auto& f = part.feed.meters[ch - Raw0];
    f = {in.get<double>(), in.get<double>(), in.get<double>(),
         in.get<double>(), in.get<double>(), in.get<double>()};
    auto trip = in.get<uint8_t>(), status = in.get<uint8_t>();
    const auto mux = in.get<uint8_t>(), range = in.get<uint8_t>();
    const auto length = in.get<uint8_t>(), count = in.get<uint8_t>();
    const auto filtered = in.get<uint8_t>(), present = in.get<uint8_t>();
    part.epoch = in.get<uint64_t>();
    part.scan = in.get<uint64_t>();
    const auto verified = in.get<uint64_t>();
    const auto rms = in.get<uint32_t>();
    in.get<uint32_t>(); // signed active power, retained in the original packet
    const auto fault = in.get<uint32_t>();
    const bool far = ch % 2;
    const auto& expected = inventory[far];
    bool bank = mux == expected[0] && range == expected[1];
    for (unsigned i = 2; i < 7; ++i)
      if (in.get<uint32_t>() != expected[i])
        bank = false;
    uint32_t flags = (trip || (fault & 2)) ? uint32_t(Alarm) : 0u;
    if (!in.end() || contract != 3 || !bank || !part.epoch || !part.scan ||
        verified != (part.scan < 12 ? 0 : part.scan - (part.scan - 1) % 11) ||
        filtered != (ch >= Filter0) || length != 3 || !count || count > (filtered ? 3 : 1) ||
        present != 1 || (rms & 0x80000000U) || name != (far ? "power_meter_1" : "power_meter_0") ||
        status ||
        !(f.a >= 0 && f.v >= 0 && std::isfinite(f.w) && std::isfinite(f.v) && std::isfinite(f.a)))
      return flags | Invalid;
    return (f.a >= .175 || f.v > 12) ? flags | Alarm : flags;
  }
  if (ch == Conductor)
  {
    if (name != "conductor_manager")
      return Invalid;
    // Preserve the complete qualified message, including its fault string.
    for (int i = 0; i < 6; ++i)
      in.get<float>();
    auto fault = in.get<uint32_t>();
    fault |= in.get<uint32_t>();
    in.get<float>();
    in.get<uint32_t>();
    in.get<float>();
    in.text();
    if (!in.end())
      return Invalid;
    return fault ? uint32_t(Alarm) : 0u;
  }
  // Derived uncertainty never substitutes for a direct channel.
  in.get<double>();
  in.get<double>();
  bool reported = in.get<uint8_t>() == 1;
  for (int i = 0; i < 7; ++i)
    in.get<double>();
  in.get<uint8_t>();
  in.get<uint8_t>();
  for (int i = 0; i < 5; ++i)
    in.get<double>();
  return (reported && in.end()) ? 0u : uint32_t(Invalid);
}
} // namespace
// Campaign electrical policy. Preserve signed watts and all raw pairs
// before evaluating the one-second window. A full window is a fault.
uint32_t Join::aggregate(int64_t t, const Power& data)
{
  while (count && history[oldest].stamp < t - 1000 * ms)
  {
    oldest = (oldest + 1) % history.size();
    --count;
  }
  if (count == history.size())
    return Overflow;
  auto& a = data.meters[0];
  auto& b = data.meters[1];
  history[(oldest + count) % history.size()] = {t, a.a + b.a, a.w + b.w};
  ++count;
  double amps = 0, w = 0;
  for (size_t i = 0; i < count; ++i)
  {
    auto& x = history[(oldest + i) % history.size()];
    if (i + 15 >= count)
      amps += x.amps;
    w += x.watts;
  }
  if (!std::isfinite(w) || (count >= 15 && amps / 15 >= .175) ||
      (t - history[oldest].stamp >= 900 * ms && w / count < -.15))
    return Alarm;
  for (const auto& m : data.meters)
    if (idle && m.v > std::sqrt(.6))
      return NotZero;
  return 0;
}
uint32_t Join::merge(Pending& x, int64_t t, uint32_t ch)
{
  if (ch == Conductor)
  {
    state.state_ns = t;
    return 0;
  }
  if (ch == Uncertainty)
  {
    state.uncertainty_ns = t;
    return 0;
  }
  auto& rows = ch <= Timer ? rail : power;
  uint32_t want = ch <= Timer ? 3u : 60u;
  // The initial DDS histories can start on different stamps. A later
  // branch may otherwise recreate a partial row already discarded when
  // another reader joined. Check each message and its own sequence in
  // accept(), but only require pairs within the shared source interval.
  int64_t common = 0;
  for (uint32_t k = 0; k < Channels; ++k)
    if ((want & (1u << k)) && first[k] > common)
      common = first[k];
  if (t < common)
    return 0;
  uint32_t issue = 0;
  Pending *match = nullptr, *empty = nullptr;
  for (auto& line : rows)
  {
    if (!line.mask)
    {
      empty = &line;
      continue;
    }
    if (line.stamp == t)
      match = &line;
    if (line.stamp < t && (!(line.mask & (1u << ch)) || t - line.stamp >= 250 * ms))
    {
      // First samples can precede discovery on another channel. Keep
      // those rows in the evidence, but never invent a complete pair.
      if (line.stamp >= common)
        issue |= Pairing;
      line.mask = 0;
      empty = &line;
    }
  }
  if (!match)
  {
    if (!empty)
      return Overflow;
    match = empty;
    *match = {};
    match->stamp = t;
  }
  if (match->mask & (1u << ch))
    return Pairing;
  if (ch == Analog)
    match->adc = x.adc;
  else if (ch == Timer)
    match->rail = x.rail;
  else
  {
    if (match->mask && match->scan != x.scan)
      return Pairing;
    match->scan = x.scan;
    match->feed.meters[ch - Raw0] = x.feed.meters[ch - Raw0];
  }
  match->mask |= 1u << ch;
  if (match->mask != want)
    return issue;
  match->mask = 0;
  if (ch > Timer)
  {
    if (t <= state.power_ns)
      return Sequence;
    state.power_ns = t;
    state.pair = match->feed;
    issue |= aggregate(t, state.pair);
    return issue;
  }
  auto& r = match->rail;
  auto& a = match->adc;
  if (t <= state.rail_ns || std::abs(a.blue_fraction * 10230 - r.raw[11]) >= .001 ||
      std::abs(a.green_fraction * 10230 - r.raw[15]) >= .001)
    return Pairing;
  if (!reference)
    reference = r.raw[8];
  if (std::abs(double(r.raw[8]) - reference) > .08 * reference)
    return Alarm;
  r.supply = a.supply;
  r.blue = a.blue;
  r.green = a.green;
  r.volts = a.green - a.blue;
  state.rail_ns = t;
  state.rail = r;
  if (idle && (r.programmed || r.blue >= .05 || r.green >= .05))
    return NotZero;
  return issue;
}
Result Join::accept(const Packet& p)
{
  uint32_t fault = 0;
  auto ch = p.channel;
  Pending part{};
  if (!state.version)
    state.generation = p.generation;
  ++state.version;
  if (ch >= Channels || p.generation <= 0 || state.generation != p.generation)
    fault |= Publisher;
  else
  {
    auto& prev = state.sequence[ch];
    auto& last = state.source[ch];
    if (p.sequence <= 0 || (prev && (p.sequence <= prev || p.sequence - prev != 1)))
      fault |= Sequence;
    if (!prev)
      ids[ch] = p.gid;
    if (ids[ch] != p.gid ||
        std::all_of(p.gid.begin(), p.gid.end(), [](uint8_t b) { return b == 0; }))
      fault |= Publisher;
    if (p.wall <= 0 || p.taken <= 0 || p.published <= 0 || p.published > p.wall)
      fault |= Clock;
    else
    {
      auto offset = p.wall - p.taken;
      if (!clock_offset)
        clock_offset = offset;
      if (std::abs(double(offset) - clock_offset) >= 50 * ms)
        fault |= Clock;
    }
    fault |= decode(p, part);
    if (ch >= Raw0 && ch <= Filter1 && !(fault & Invalid))
    {
      if (!epoch)
        epoch = part.epoch;
      if (epoch != part.epoch)
        fault |= Publisher;
      if (scans[ch] && part.scan != scans[ch] + 1)
        fault |= Sequence;
      scans[ch] = part.scan;
    }
    int64_t t = part.stamp;
    if (t <= 0 || t > p.wall)
      fault |= Clock;
    if (t <= last)
      fault |= Sequence;
    if (!first[ch])
      first[ch] = t;
    if (last && t > last && ch <= Filter1 && t - last > (ch <= Timer ? 65 : 55) * ms)
      fault |= Lag;
    if (!(fault & (Invalid | Clock | Sequence | Publisher)))
      fault |= merge(part, t, ch);
    prev = p.sequence;
    if (t > last)
      last = t;
  }
  state.flags |= fault;
  return {state, fault, part.stamp};
}
uint32_t Snapshot::check(int64_t now) const
{
  auto result = flags;
  if (!rail_ns || !power_ns || !state_ns || !uncertainty_ns)
    result |= Startup;
  auto old = [&](int64_t value, int64_t limit) { return now < value || now - value >= limit; };
  if (old(rail_ns, 65 * ms) || old(power_ns, 250 * ms) || old(state_ns, 215 * ms) ||
      old(uncertainty_ns, 215 * ms))
    result |= Lag;
  return result;
}
} // namespace station::electric
