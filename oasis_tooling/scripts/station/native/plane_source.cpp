// Copyright (C) 2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "ring_reader.hpp"

#include <sys/socket.h>

namespace station
{
// Disconnected Linux shadow only. The caller owns both descriptors and the
// exact generation. Never retain an image reference after the callback.
using Visit = int (*)(const Image*);
extern "C" int station_visit(
    int fd, int peer, int64_t generation, int64_t end, int64_t gap, Visit visit)
{
  int kind = 0;
  socklen_t size = sizeof kind;
  if (!visit || end <= ns() || gap <= 0 || gap > std::numeric_limits<int64_t>::max() - end ||
      generation <= 0 || getsockopt(peer, SOL_SOCKET, SO_TYPE, &kind, &size) ||
      kind != SOCK_SEQPACKET)
    return 1;
  const auto parent = getppid();
  return readRing(
      fd, generation,
      [&](Ring& ring)
      {
        const auto start = ns();
        const int64_t dropped = ring.dropped, failed = ring.failed;
        int64_t previous = -1;
        auto deadline = std::min(end, start + gap);
        while (auto* slot = waitForSlot(ring, previous, deadline, peer, parent))
        {
          const auto& e = slot->image.e;
          if (e.ready_ns < start)
          {
            slot->state = 0;
            continue;
          }
          previous = e.sequence;
          const bool ok = !ring.closed && ns() < deadline && e.sensor_ns > 0 && e.sensor_ns < end &&
                          ring.generation == generation && e.generation == generation &&
                          ring.dropped == dropped && e.dropped == dropped &&
                          ring.failed == failed && e.failed == failed && visit(&slot->image) == 1;
          if (ok)
            deadline = std::min(end, e.sensor_ns + gap);
          slot->state = 0;
          if (!ok)
            return 5;
        }
        return 6; // Any interruption retires the sender, including deadline and peer loss
      });
}
} // namespace station
