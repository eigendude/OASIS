/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "imu/spu/Reader.hpp"

#include <charconv>
#include <chrono>
#include <iostream>
#include <string_view>
#include <thread>

using namespace std::chrono;
int main(int argc, char** argv)
{
  unsigned secondsToRead{};
  if (argc < 2 || argc > 4)
    return 2;
  const auto end = argv[1] + std::string_view(argv[1]).size();
  const auto parsed = std::from_chars(argv[1], end, secondsToRead);
  // Bounded recording only, up to five minutes
  if (parsed.ec != std::errc{} || parsed.ptr != end || !secondsToRead || secondsToRead > 300)
    return 2;
  const std::string only = argc >= 3 && std::string_view(argv[2]) != "all" ? argv[2] : "";
  const std::string_view mode = argc == 4 ? argv[3] : "";
  const bool inspect = mode == "inspect" && only == "las";
  const bool paired = mode == "paired" && (only.empty() || only == "las");
  if (!mode.empty() && mode != "poll" && !inspect && !paired)
    return 2;
  using OASIS::SPU::LidReports;
  const auto reports = paired    ? LidReports::Paired
                       : inspect ? LidReports::Inspect
                                 : LidReports::Nominal;
  OASIS::SPU::Reader reader(only, paired ? 20 : inspect ? 5 : mode == "poll" ? 15 : 0, reports);
  const auto until = steady_clock::now() + seconds(secondsToRead);
  std::cout << "product,event,registry,generation,sequence,lost,status,id,source,receipt,numer,"
               "denom,wall,stamp,bracket,valid,hex\n";
  auto write = [&]
  {
    static constexpr char hex[] = "0123456789abcdef";
    for (const auto& r : reader.Drain())
    {
      std::cout << r.product << ',' << r.event << ',' << r.registry << ',' << r.generation << ','
                << r.sequence << ',' << r.lost << ',' << r.status << ',' << r.id << ',' << r.source
                << ',' << r.receipt << ',' << r.numer << ',' << r.denom << ',' << r.wall << ','
                << r.stamp << ',' << r.bracket << ',' << r.valid << ',';
      for (const auto b : r.data)
        std::cout << hex[b >> 4] << hex[b & 15];
      std::cout << '\n';
    }
  };
  while (steady_clock::now() < until && std::cout)
  {
    std::this_thread::sleep_for(milliseconds(20));
    write();
  }
  reader.Stop();
  write();
  std::cout.flush();
  return std::cout ? 0 : 1;
}
