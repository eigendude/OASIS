// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
// No ROS, command publisher, drive interface or serial access.
#include "supervisor.hpp"

#include <array>
#include <charconv>
#include <iostream>
#include <vector>
using namespace station;
int main(int argc, char** argv)
{
  if (argc != 2)
    return 2;
  int n = 0;
  auto arg = argv[1];
  auto end = arg + std::strlen(arg);
  auto r = std::from_chars(arg, end, n);
  if (r.ec != std::errc{} || r.ptr != end || n < 1 || n > 10000)
    return 2;
  std::vector<std::array<int64_t, 8>> samples;
  samples.reserve(5 * n);
  for (int i = 0; i < n; ++i)
  {
    for (int j = 0; j < 5; ++j)
    {
      int delay = std::array<int, 5>{1, 10, 2, 20, 5}[(j + i) % 5];
      auto start = ns();
      Supervisor s;
      Event event{1,     Open,  1,     start, 2, 3, 4, start + 100 * ms,
                  start, start, start, start, 1, 1, 0, 0};
      s.step(event, start);
      if (!s.predict({2, 3, 4, 1, start, start, start, start + delay * ms}, start))
        return 3;
      auto due = s.deadline();
      int64_t wake;
      do
      {
        if (wait_ready(nullptr, 0, due))
          return 4;
        wake = ns();
      } while (wake < due);
      auto begin = ns();
      s.check(begin);
      samples.push_back({i, delay, start, due, wake, begin, ns(), s.state});
    }
  }
  for (auto& v : samples)
  {
    for (auto x : v)
      std::cout << x << ' ';
    std::cout << '\n';
  }
  return !std::cout;
}
