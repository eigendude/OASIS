// Copyright (C) 2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "planes.hpp"

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <limits>

#include <fcntl.h>
#include <linux/futex.h>
#include <poll.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

namespace station
{
// Borrow a pre-opened descriptor. Only the single CAS owner may take slots.
template<class Read>
int readRing(int fd, int64_t generation, Read read)
{
  struct stat st{};
  if (fd < 0 || fstat(fd, &st) || !S_ISREG(st.st_mode) || st.st_uid != getuid() ||
      st.st_size != sizeof(Ring))
    return 2;
  void* p = mmap(nullptr, sizeof(Ring), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  if (p == MAP_FAILED)
    return 3;
  auto& ring = *static_cast<Ring*>(p);
  // A control-group SIGINT can kill the former reader while capture
  // continues. Reclaim only a demonstrably dead PID with a successful
  // CAS. An inaccessible or reused PID is still busy.
  auto owner = ring.reader.load();
  if (ring.version != Ring::magic || (generation && generation != ring.generation) || owner < 0 ||
      owner > std::numeric_limits<pid_t>::max() ||
      (owner && (kill(static_cast<pid_t>(owner), 0) == 0 || errno != ESRCH)) ||
      !ring.reader.compare_exchange_strong(owner, getpid()))
  {
    munmap(p, sizeof(Ring));
    return 4;
  }
  if (owner)
  {
    for (auto& slot : ring.slots)
    {
      int abandoned = 3;
      slot.state.compare_exchange_strong(abandoned, 0);
    }
  }

  int result = read(ring);
  ring.reader = 0;
  munmap(p, sizeof(Ring));
  return result;
}

inline Slot* waitForSlot(Ring& ring, int64_t previous, int64_t end, int observer, pid_t parent)
{
  pollfd link{observer, POLLIN, 0};
  while (!ring.closed && ns() < end)
  {
    // A parent crash must release the single-reader slot.
    if (observer >= 0 && (getppid() != parent || poll(&link, 1, 0) != 0))
      return nullptr;
    int wake = ring.wake;
    int64_t wait_ns = 50000000;
    if (auto* slot = ring.take(previous, ns(), wait_ns))
      return slot;
    const auto remaining = end - ns();
    if (remaining <= 0)
      return nullptr;
    timespec limit{0, static_cast<long>(std::min(remaining, wait_ns))};
    syscall(SYS_futex, &ring.wake, FUTEX_WAIT, wake, &limit, nullptr, 0);
  }

  return nullptr;
}
} // namespace station
