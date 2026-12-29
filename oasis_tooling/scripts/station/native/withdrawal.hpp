// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
namespace station
{
// Process-local, monotonic ns. A prediction supplies neither permission,
// evidence nor a lease refresh. The committed cut can only move earlier.
struct Prediction
{
  int64_t owner, reservation, generation, revision, observed, received, decided, cut;
};
struct Withdrawal
{
  int64_t due = 0, revision = 0;
  bool shorten(const Prediction& p, int64_t now, int64_t cap)
  {
    if (p.revision <= revision || p.observed <= 0 || p.received < p.observed ||
        p.decided < p.received || p.decided > now || p.cut <= 0 || p.cut > cap ||
        (due && p.cut > due))
      return false;
    revision = p.revision;
    due = p.cut < now ? now : p.cut;
    return true;
  }
};
// Same monotonic, interruptible wait in the native supervisor and the
// isolated timing experiment. Nonpositive deadline means no timer.
int wait_ready(int* descriptors, int count, int64_t deadline);
} // namespace station
