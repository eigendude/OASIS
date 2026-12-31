// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "attachment.hpp"
#include "mailbox.hpp"

#include <array>
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <future>
#include <thread>
#include <vector>

void require(bool ok)
{
  if (!ok)
    std::abort();
}

int main()
{
  std::vector<Tick> memory(station_mail_size() / 8);
  void* m = memory.data();
  station_mail_init(m);
  std::vector<Byte> frame(461056, 17);
  std::array<Byte, 512> row{};
  std::memcpy(row.data(), frame.data(), 256);
  double u = 320;
  std::memcpy(row.data() + 256, &u, 8);
  auto stage = [&](int mode) { return station_stage(m, frame.data(), row.data(), mode, 235, 100); };
  require(!station_take(m) && !station_publish(m));
  require(stage(1) == 9216 + 768 && !station_take(m));
  auto offset = 256 + 235 * 640 + 246;
  frame[offset] = 55;
  require(station_publish(m));
  auto a = station_take(m);
  require(a && a[offset] == 17 && !station_take(m));
  require(station_current(m, 99) && !station_current(m, 100));
  require(stage(3) == 293888 && station_publish(m));
  require(!stage(3) && !station_current(m, 5));
  station_release(m);
  require(station_take(m)[offset] == 55 && !station_current(m, 5));
  station_release(m);
  require(stage(1));
  station_gap(m);
  require(!station_publish(m) && !station_take(m));
  row[51] = 0;
  require(!stage(1));
  row[51] = 17;
  require(stage(1) && station_publish(m) && station_take(m));
  std::atomic<bool> started{false}, cancelled{false};
  std::thread consumer(
      [&]
      {
        require(station_current(m, 1));
        started = true;
        while (!cancelled)
          std::this_thread::yield();
        require(!station_current(m, 1));
        station_release(m);
      });
  while (!started)
    std::this_thread::yield();
  station_retire(m);
  cancelled = true;
  consumer.join();
  require(!stage(1) && !station_publish(m));
  using Tap = station::optional::Attachment;
  std::promise<int> copied;
  auto result = copied.get_future();
  Tap tap(&copied,
          [](void* ptr, void* state, const Byte* p)
          {
            require(station_current(state, Tap::now()));
            static_cast<std::promise<int>*>(ptr)->set_value(p[256 + 235 * 640 + 246]);
          });
  tap.stage(frame.data(), row.data(), 1, 235, Tap::now() + 1000000000);
  frame[offset] = 0;
  require(result.wait_for(std::chrono::milliseconds(2)) == std::future_status::timeout);
  tap.released();
  require(result.wait_for(std::chrono::seconds(1)) == std::future_status::ready &&
          result.get() == 55);
  tap.withdraw();
  tap.stop();
  Tap disabled(nullptr, nullptr);
  disabled.stage(nullptr, nullptr, 0, 0, 0);
  disabled.released();
}
