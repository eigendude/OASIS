// Copyright (C) 2026-2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "panel.hpp"

#include <array>
#include <atomic>
#include <cstring>
#include <ctime>

namespace station
{
inline int64_t ns(clockid_t domain = CLOCK_MONOTONIC)
{
  timespec t{};
  clock_gettime(domain, &t);
  return t.tv_sec * 1000000000LL + t.tv_nsec;
}
struct Exposure
{
  int64_t version, generation, sequence, sensor_ns, header_ns, complete_ns, available_ns, ready_ns;
  int64_t exposure_us, frame_us, crop_x, crop_y, crop_w, crop_h;
  int64_t cols, rows, format, stride, planes, offset_y, offset_u, offset_v;
  int64_t used, length, dropped, failed, request, frame_ns, pid, copy_cpu_ns, gain_micro, ordinal;
};
static_assert(sizeof(Exposure) == 32 * 8);
struct Image
{
  Exposure e;
  std::array<uint8_t, bytes> pixels;
};
static_assert(sizeof(Image) == bytes + 256);

inline bool validLayout(const Exposure& e)
{
  return e.format == int(Format::Bt601Full) && e.cols == width && e.rows == height &&
         e.stride >= width && e.stride <= 8192 && e.stride % 2 == 0 &&
         (e.planes == 1 || e.planes == 3) && !e.offset_y && e.offset_u == e.stride * height &&
         e.offset_v == e.offset_u * 5 / 4 && e.used >= e.offset_u * 3 / 2 && e.length >= e.used;
}

inline bool pack(Image& image, const uint8_t* source)
{
  const auto& e = image.e;
  if (!source || !validLayout(e))
    return false;
  auto* dest = image.pixels.data();
  // After layout validation, tightly packed Y, U and V are one span
  if (e.stride == width)
  {
    std::memcpy(dest, source, bytes);
    return true;
  }
  for (int plane = 0; plane < 3; plane++)
  {
    int div = plane ? 2 : 1;
    for (int row = 0; row < height / div; row++)
    {
      std::memcpy(dest, source, width / div);
      dest += width / div;
      source += e.stride / div;
    }
  }
  return true;
}
struct alignas(64) Slot
{
  // Empty -> copying -> ready -> reading -> empty. No overwrites.
  std::atomic<int> state{0};
  Image image;
};
struct Video
{
  std::atomic<int64_t> sequence{-1}, start{0}, encoded{0}, published{0};
};
struct Ring
{
  static constexpr int64_t magic = 0x31564c534953414f;
  std::atomic<int> wake{0};
  std::atomic<int64_t> version{0}, ordinal{0}, dropped{0}, failed{0}, closed{0}, reader{0};
  int64_t generation;
  std::array<Slot, 4> slots;
  std::array<Video, 128> video;
  Slot* reserve()
  {
    for (auto& s : slots)
    {
      int empty = 0;
      if (s.state.compare_exchange_strong(empty, 1))
        return &s;
    }
    dropped++;
    return nullptr;
  }
  // One reader. Concurrent callbacks can finish a later copy first.
  // Only the reader can defer consumption. Keep the older slot writable,
  // never spin, and surface an unresolved gap with its original timestamps.
  static constexpr int64_t reorder_ns = 16000000;
  Slot* take(int64_t previous, int64_t now, int64_t& wait_ns)
  {
    Slot* pick = nullptr;
    for (auto& s : slots)
      if (s.state.load() == 2 && (!pick || s.image.e.sequence < pick->image.e.sequence))
        pick = &s;
    if (pick)
    {
      const auto& e = pick->image.e;
      if (previous >= 0 && e.sequence > previous && e.sequence - previous > 1)
      {
        auto elapsed = now > e.ready_ns ? now - e.ready_ns : 0;
        if (elapsed < reorder_ns)
        {
          wait_ns = reorder_ns - elapsed;
          return nullptr;
        }
      }
      pick->state.store(3);
    }
    return pick;
  }
};
static_assert(std::atomic<int>::is_always_lock_free && std::atomic<int64_t>::is_always_lock_free);
} // namespace station
