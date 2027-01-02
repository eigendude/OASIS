// Copyright (C) 2026-2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "reader.hpp"
#ifdef STATION_PRIVATE_ATTACHMENT
#include "travel/worker/reader_bridge.hpp"
#endif

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <thread>

#include <opencv2/core.hpp>
#include <sys/socket.h>
#include <unistd.h>
#ifdef __linux__
#include <cerrno>
#include <csignal>
#include <limits>

#include <fcntl.h>
#include <linux/futex.h>
#include <poll.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#endif

namespace station
{
#ifdef __linux__
int run(Worker& w,
        const char* path,
        int64_t end
#ifdef STATION_PRIVATE_ATTACHMENT
        ,
        optional::Binding* binding = nullptr
#endif
)
{
  int fd = open(path, O_RDWR | O_CLOEXEC | O_NOFOLLOW);
  struct stat st{};
  if (fd < 0 || fstat(fd, &st) || !S_ISREG(st.st_mode) || st.st_uid != getuid() ||
      st.st_size != sizeof(Ring))
    return 2;
  void* p = mmap(nullptr, sizeof(Ring), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  close(fd);
  if (p == MAP_FAILED)
    return 3;
  auto& ring = *static_cast<Ring*>(p);
  // A control-group SIGINT can kill the former reader while capture
  // continues. Reclaim only a demonstrably dead PID with a successful
  // CAS. An inaccessible or reused PID is still busy.
  auto owner = ring.reader.load();
  if (ring.version != Ring::magic || owner < 0 || owner > std::numeric_limits<pid_t>::max() ||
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
  auto start = ns();
  int64_t initial = ring.ordinal, drop = ring.dropped, bad = ring.failed, skipped = 0;
  auto parent = getppid();
  pollfd link{w.observer, POLLIN, 0};
  while (!ring.closed && ns() < end)
  {
    // A parent crash must release the single-reader slot.
    if (w.observer >= 0 && (getppid() != parent || poll(&link, 1, 0) != 0))
      break;
    int wake = ring.wake;
    int64_t wait_ns = 50000000;
    if (auto* slot = ring.take(w.last, ns(), wait_ns))
    {
      auto notice = ns();
#ifdef STATION_PRIVATE_ATTACHMENT
      if (binding && slot->image.e.ready_ns >= start)
      {
        optional::submit(w, *slot, notice, &ring, *binding);
        continue;
      }
#endif
      if (slot->image.e.ready_ns < start)
        ++skipped;
      else
        w.process(slot->image, notice, &ring);
      slot->state = 0;
    }
    else
    {
      timespec limit{0, static_cast<long>(wait_ns)};
      syscall(SYS_futex, &ring.wake, FUTEX_WAIT, wake, &limit, nullptr, 0);
    }
  }
  auto gaps = ring.dropped - drop, fail = ring.failed - bad;
  std::cout << "generation " << ring.generation << " initial " << initial << " final "
            << ring.ordinal << " dropped " << gaps << " failed " << fail << " startup " << skipped
            << " closed " << ring.closed << '\n';
  int result = ring.closed || gaps || fail || !w.count ? 5 : 0;
  ring.reader = 0;
  munmap(p, sizeof(Ring));
  return result;
}
#endif
} // namespace station
int main(int argc, char** argv)
{
  using namespace station;
  if (argc != 9 && argc != 10)
  {
    std::cerr << "ring|replay:file supervisor_fd telemetry_fd duration_s raw_offset_s raw_seconds "
                 "event_file raw_file [observer_fd]\n";
    return 64;
  }
  cv::setNumThreads(1);
  auto q = std::make_unique<Queue>();
  std::ofstream events(argv[7], std::ios::binary), raw(argv[8], std::ios::binary);
  if (!events || !raw)
    return 6;
  q->live = argc == 10;
  const auto duration = atoll(argv[6]);
  if (duration > 0)
    q->images.resize(8);
  // Only the explicit live discard mode can omit the evidence writer
  q->discard = q->live && !duration && std::string(argv[7]) == "/dev/null" &&
               std::string(argv[8]) == "/dev/null";
  auto start = ns();
  Worker w{*q, atoi(argv[2]), atoi(argv[3])};
  if (argc == 10)
    w.observer = atoi(argv[9]);
  w.raw_start = start + atoll(argv[5]) * 1000000000LL;
  w.raw_end = w.raw_start + duration * 1000000000LL;
  int rc = 7;
  std::thread writer;
  if (!q->discard)
  {
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, q->notice))
      return 6;
    writer = std::thread([&] { q->drain(events, raw); });
  }
  if (std::string(argv[1]).find("replay:") == 0)
  {
    std::ifstream input(argv[1] + 7, std::ios::binary);
    auto image = std::make_unique<Image>();
    while (input.read(reinterpret_cast<char*>(image.get()), sizeof(Image)))
      w.process(*image, ns(), nullptr);
    rc = !input.eof() || input.gcount() || !w.count ? 8 : 0;
  }
#ifdef __linux__
  else
    rc = run(w, argv[1], start + atoll(argv[4]) * 1000000000LL);
#endif
  q->finish = true;
  q->notify();
  if (writer.joinable())
    writer.join();
  events.close();
  raw.close();
  std::cout << "processed " << w.count << " discontinuities " << w.missing << " logged "
            << q->written << " supervisor_failed " << w.local_drop << " remote_failed "
            << w.remote_drop << " requested " << w.archive_requested << " stored " << q->saved
            << " archive_failed " << w.archive_drop << " discarded " << q->discarded
            << " observer_failed " << w.observer_drop << '\n';
  if (!events || !raw || w.archive_drop || w.local_drop || w.remote_drop ||
      w.count != int64_t(q->written + q->discarded))
    return 9;
  return rc;
}
