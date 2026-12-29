// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "supervisor.hpp"

#include <charconv>
#include <cstring>
int main(int argc, char** argv)
{
  if (argc != 4)
    return 64;
  int fd[3];
  for (int i = 0; i < 3; i++)
  {
    auto arg = argv[i + 1];
    auto end = arg + std::strlen(arg);
    auto result = std::from_chars(arg, end, fd[i]);
    if (result.ec != std::errc{} || result.ptr != end || fd[i] < 3)
      return 64;
  }
  return station::station_serve(fd[0], fd[1], fd[2]);
}
