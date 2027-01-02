// Copyright (C) 2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "ring_reader.hpp"

#include <cassert>
#include <chrono>
#include <new>
#include <thread>

#include <sys/socket.h>

using namespace station;

extern "C" int station_visit(int, int, int64_t, int64_t, int64_t, int (*)(const Image*));

namespace
{
int received = 0;
int visit(const Image* frame)
{
  ++received;
  assert(frame->e.sequence == received);
  assert(frame->pixels.back() == received);
  return received < 2;
}
} // namespace

int main()
{
  int fd = memfd_create("replay", MFD_CLOEXEC);
  int peer[2];
  assert(fd >= 0 && !socketpair(AF_UNIX, SOCK_SEQPACKET, 0, peer));
  auto run = [&](int generation)
  { return station_visit(fd, peer[0], generation, ns() + 1000000000, 200000000, visit); };
  assert(run(1) == 2);
  assert(!ftruncate(fd, sizeof(Ring)));
  void* addr = mmap(nullptr, sizeof(Ring), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  assert(addr != MAP_FAILED);
  auto& ring = *new (addr) Ring{};
  ring.version = Ring::magic;
  ring.generation = 1;
  assert(run(2) == 4 && !ring.reader);
  ring.reader = getpid();
  assert(run(1) == 4 && ring.reader == getpid());
  ring.reader = 0;
  // A stale slot must be released before the first callback. Subsequent
  // samples must remain owned until the callback returns, including refusal.
  auto* old = ring.reserve();
  old->image.e.ready_ns = 1;
  old->state = 2;
  std::thread frames(
      [&]
      {
        while (old->state != 0)
          std::this_thread::yield();
        for (int i = 1; i <= 2; ++i)
        {
          auto* s = ring.reserve();
          assert(s);
          s->image.e.sensor_ns = s->image.e.ready_ns = ns();
          s->image.e.generation = 1;
          s->image.e.sequence = i;
          s->image.pixels.back() = i;
          s->state = 2;
          ++ring.wake;
          syscall(SYS_futex, &ring.wake, FUTEX_WAKE, 1, nullptr, nullptr, 0);
        }
      });
  assert(run(1) == 5);
  frames.join();
  assert(received == 2 && !ring.reader);
  for (auto& s : ring.slots)
    assert(s.state == 0);
  // A vanished producer cannot keep a stale socket open until the run deadline
  auto before = ns();
  assert(station_visit(fd, peer[0], 1, before + 1000000000, 10000000, visit) == 6);
  assert(!ring.reader && ns() - before < 500000000);
  close(peer[1]);
  assert(run(1) == 6 && !ring.reader && received == 2);
  close(peer[0]);
  munmap(addr, sizeof(Ring));
  close(fd);
}
