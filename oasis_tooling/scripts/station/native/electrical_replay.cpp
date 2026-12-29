// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "electrical.hpp"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
namespace e = station::electric;
static int64_t now()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
int main(int argc, char** argv)
{
  if (argc != 2 || (std::string(argv[1]) != "history" && std::string(argv[1]) != "idle"))
    return 2;
  e::Join join(std::string(argv[1]) == "idle");
  auto bus = std::make_unique<e::Intake>();
  e::Packet p{};
  std::cout << std::setprecision(17);
  while (std::cin.read(reinterpret_cast<char*>(&p), sizeof(p)))
  {
    auto start = now();
    auto r = join.accept(p);
    bus->offer(r.snapshot);
    auto parsed = now();
    auto issue = bus->inspect(p.wall);
    auto end = now();
    auto& q = bus->current;
    std::cout << q.version << ' ' << p.channel << ' ' << p.sequence << ' ' << r.source << ' '
              << r.fault << ' ' << issue << ' ' << q.rail_ns << ' ' << q.power_ns << ' '
              << q.rail.programmed << ' ' << q.rail.supply << ' ' << q.rail.blue << ' '
              << q.rail.green << ' ' << q.rail.volts << ' ' << parsed - start << ' ' << end - parsed
              << ' ' << p.wall << ' ' << p.taken << ' ' << q.rail.reverse << ' ' << q.rail.watchdog;
    for (auto& m : q.pair.meters)
      std::cout << ' ' << m.v << ' ' << m.a << ' ' << m.w;
    std::cout << '\n';
  }
  return !std::cin.eof() || std::cin.gcount() || !std::cout || !bus->current.version ? 1 : 0;
}
