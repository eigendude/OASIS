// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "mailbox.hpp"

#include <array>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace
{
void require(bool ok)
{
  if (!ok)
    std::abort();
}

// Compare all bytes, including uncopied regions, with a fresh slot
void check(int mode, int first, int centre, bool tips)
{
  std::vector<Tick> storage(station_mail_size() / sizeof(Tick));
  auto* m = storage.data();
  station_mail_init(m);
  std::vector<Byte> frame(461056);
  for (size_t i = 0; i < frame.size(); ++i)
    frame[i] = Byte(1 + i % 251);
  std::array<Byte, 512> row;
  row.fill(99);
  std::memcpy(row.data(), frame.data(), 256);
  double u = centre;
  std::memcpy(row.data() + 256, &u, 8);

  std::vector<Byte> expected(frame.size() + row.size());
  std::memcpy(expected.data(), row.data(), 256);
  std::memcpy(expected.data() + frame.size(), row.data(), row.size());
  int bytes = 512;
  for (int y = 0; y < 480; ++y)
    for (int x = 0; x < 640; ++x)
    {
      bool print = x >= 160 && x < 480 && y >= 32 && y < 170;
      bool band = y >= 170 && y < 448;
      bool tip = tips && x >= 512 && y >= 448 && y < 460;
      bool flow = (mode & 1) && centre >= 76 && centre <= 590 && y >= first && y < first + 96 &&
                  x >= centre - 74 && x < centre + 22;
      if (((mode & 2) && (print || band || tip)) || flow)
      {
        auto offset = 256 + y * 640 + x;
        expected[offset] = frame[offset];
        ++bytes;
      }
    }
  if (mode & 2)
    for (int k = 0; k < 2; ++k)
    {
      int at = 256 + 640 * 480 + k * 320 * 240 + 85 * 320;
      std::memcpy(expected.data() + at, frame.data() + at, 111 * 320);
      bytes += 111 * 320;
    }
  int n = tips ? station_stage_tips(m, frame.data(), row.data(), first, 100)
               : station_stage(m, frame.data(), row.data(), mode, first, 100);
  require(n == bytes);
  std::memset(frame.data(), 0, frame.size());
  row.fill(0);
  require(station_publish(m));
  auto* p = station_take(m);
  require(p && !std::memcmp(p, expected.data(), expected.size()));
  require(station_current(m, 99) && !station_current(m, 100));
  station_release(m);
}
} // namespace
int main()
{
  for (int mode : {1, 2, 3})
    for (int centre : {75, 76, 185, 320, 535, 590, 591})
      for (int first : {0, 100, 169, 235, 353, 384})
        check(mode, first, centre, false);
  check(3, 235, 320, true);
  check(3, 384, 590, true);
  check(3, 384, 563, true);
}
