// Copyright (C) 2026-2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "supervisor.hpp"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>

#include <sys/socket.h>
#include <unistd.h>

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
  // Allocate the eight raw slots before capture only for a requested archive
  std::vector<Image> images;
  bool discard = false;
  uint64_t discarded = 0;
  std::array<Record, 256> rows;
  std::atomic<uint64_t> written{0}, received{0}, stored{0}, saved{0};
  std::atomic<bool> finish{false};
  bool live = false;
  int notice[2]{-1, -1};
  ~Queue()
  {
    for (int fd : notice)
      if (fd >= 0)
        close(fd);
  }
  // Only the trace writer can wait. Coalesce work by draining all available
  // records after each wake. A full socket already contains a notification.
  void notify()
  {
    if (notice[0] < 0)
      return;
    ssize_t n;
    do
      n = send(notice[0], "!", 1, MSG_DONTWAIT | MSG_NOSIGNAL);
    while (n < 0 && errno == EINTR);
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
      shutdown(notice[0], SHUT_WR);
  }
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
      {
        char buf[256];
        ssize_t n;
        do
          n = recv(notice[1], buf, sizeof buf, 0);
        while (n < 0 && errno == EINTR);
        if (n <= 0)
        {
          events.setstate(std::ios::badbit);
          return;
        }
      }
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
  int64_t observer_drop = 0;
  int64_t raw_start = 0, raw_end = 0;
  // The ordinary build has no optional observer or extra runtime dependencies
  struct Ignore
  {
    void operator()(const Image&, const Record&) const noexcept {}
  };
  template<class After = Ignore>
  void process(const Image& image, int64_t notice, const Ring* ring, After after = {})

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
    if (observer >= 0 && send(observer, &r, sizeof r, MSG_DONTWAIT | MSG_NOSIGNAL) != sizeof r)
      ++observer_drop;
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
    if (q.discard)
      ++q.discarded;
    else if (q.received - q.written < q.rows.size())
    {
      q.rows[q.received % q.rows.size()] = r;
      ++q.received;
    }
    if (!q.discard)
      q.notify();
    ++count;
    static_assert(noexcept(after(image, r)));
    after(image, r);
  }
};
} // namespace station
