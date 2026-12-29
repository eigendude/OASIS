// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "supervisor.hpp"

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
struct Record
{
  Exposure e;
  Observation o;
  int64_t notice, start, done, wall, cpu, submitted, send_error, archive, continuous,
      prior_video_seq, begin, encoded, published;
};
static_assert(sizeof(Record) == 512);
struct Queue
{
  std::array<Image, 8> images;
  std::array<Record, 256> rows;
  std::atomic<uint64_t> written{0}, received{0}, stored{0}, saved{0};
  std::atomic<bool> finish{false};
  bool live = false;
  // Only this thread can wait on a filesystem. Missing rows or failed
  // writes invalidate evidence closure, never delay detector or acquisition.
  void drain(std::ofstream& events, std::ofstream& raw)
  {
    while (!finish || written < received || saved < stored)
    {
      if (written < received)
      {
        auto& row = rows[written % rows.size()];
        if (!live || written < 45000)
          events.write(reinterpret_cast<const char*>(&row), sizeof row);
        ++written;
      }
      else if (saved < stored)
      {
        auto& image = images[saved % images.size()];
        raw.write(reinterpret_cast<const char*>(&image), sizeof image);
        ++saved;
      }
      else
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }
};
struct Worker
{
  Queue& q;
  int supervisor, telemetry;
  int observer = -1;
  int64_t count = 0, missing = 0, remote_drop = 0, local_drop = 0, archive_drop = 0,
          archive_requested = 0, last = -1, stamp = 0;
  int64_t raw_start = 0, raw_end = 0;
  void process(const Image& image, int64_t notice, const Ring* ring)
  {
    Record r{};
    auto& e = image.e;
    r.e = e;
    r.notice = notice;
    auto cpu = ns(CLOCK_THREAD_CPUTIME_ID);
    r.start = ns();
    bool valid = e.version == 1 && e.format == int(Format::Bt601Full) && e.cols == width &&
                 e.rows == height && e.sensor_ns > 0 && e.header_ns > 0 && e.exposure_us > 0;
    if (!valid || !station_detect(image.pixels.data(), bytes, Format(e.format), &r.o))
      r.o.reason = Reason::Format;
    r.done = ns();
    r.wall = ns(CLOCK_REALTIME);
    r.cpu = ns(CLOCK_THREAD_CPUTIME_ID) - cpu;
    r.continuous = last >= 0 && e.sequence == last + 1 && e.sensor_ns > stamp;
    if (count && !r.continuous)
      ++missing;
    last = e.sequence;
    stamp = e.sensor_ns;
    Event out{};
    out.version = 1;
    out.kind = Optical;
    out.id = e.ordinal;
    out.sent = r.done;
    out.generation = e.generation;
    out.optical = e.sensor_ns;
    out.sequence = e.sequence;
    out.verified = r.o.reason == Reason::Observed;
    if (out.verified)
      out.position_nm = std::llround(r.o.s_m * 1e9);
    if (supervisor >= 0 &&
        send(supervisor, &out, sizeof out, MSG_DONTWAIT | MSG_NOSIGNAL) != sizeof out)
    {
      ++local_drop;
      r.send_error = 1;
    }
    r.submitted = ns();
    // The owner has a separate datagram queue. A stalled ROS relay
    // cannot block it. Only exact matches can replace duplicate work.
    if (observer >= 0)
      send(observer, &r, sizeof r, MSG_DONTWAIT | MSG_NOSIGNAL);
    if (telemetry >= 0 && send(telemetry, &r, sizeof r, MSG_DONTWAIT | MSG_NOSIGNAL) != sizeof r)
      ++remote_drop;
    r.archive = -1;
    if (r.start >= raw_start && r.start < raw_end)
    {
      ++archive_requested;
      if (q.stored - q.saved < q.images.size())
      {
        r.archive = q.stored.load();
        q.images[r.archive % q.images.size()] = image;
        ++q.stored;
      }
      else
        ++archive_drop;
    }
    // Sample the encoder ledger after a lag, without a dependency on it.
    r.prior_video_seq = -1;
    if (ring && e.sequence >= 16)
    {
      auto target = e.sequence - 16;
      auto& v = ring->video[target % ring->video.size()];
      if (v.sequence == target)
      {
        r.begin = v.start;
        r.encoded = v.encoded;
        r.published = v.published;
        if (v.sequence == target)
          r.prior_video_seq = target;
      }
    }
    if (q.received - q.written < q.rows.size())
    {
      q.rows[q.received % q.rows.size()] = r;
      ++q.received;
    }
    ++count;
  }
};
#ifdef __linux__
int run(Worker& w, const char* path, int64_t end)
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
  auto start = ns();
  q->live = argc == 10;
  Worker w{*q, atoi(argv[2]), atoi(argv[3])};
  if (argc == 10)
    w.observer = atoi(argv[9]);
  w.raw_start = start + atoll(argv[5]) * 1000000000LL;
  w.raw_end = w.raw_start + atoll(argv[6]) * 1000000000LL;
  int rc = 7;
  std::thread writer([&] { q->drain(events, raw); });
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
  writer.join();
  events.close();
  raw.close();
  std::cout << "processed " << w.count << " discontinuities " << w.missing << " logged "
            << q->written << " supervisor_failed " << w.local_drop << " remote_failed "
            << w.remote_drop << " requested " << w.archive_requested << " stored " << q->saved
            << " archive_failed " << w.archive_drop << '\n';
  if (!events || !raw || w.archive_drop || w.local_drop || w.remote_drop ||
      w.count != int64_t(q->written))
    return 9;
  return rc;
}
