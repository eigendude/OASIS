// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "planes.hpp"

#include <cerrno>
#include <cstdlib>
#include <new>
#include <stdexcept>
#include <string>

#include <fcntl.h>
#include <linux/dma-buf.h>
#include <linux/futex.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <unistd.h>
namespace station
{
// One mapping per camera start. The reader holds no DMA or request reference.
class Tap
{
  Ring* ring = nullptr;
  std::string name;
  void notify()
  {
    ring->wake.fetch_add(1);
    syscall(SYS_futex, &ring->wake, FUTEX_WAKE, 1, nullptr, nullptr, 0);
  }
  static bool sync(int fd, uint64_t op)
  {
    dma_buf_sync s{DMA_BUF_SYNC_READ | op};
    int rc;
    do
    {
      rc = ioctl(fd, DMA_BUF_IOCTL_SYNC, &s);
    } while (rc < 0 && (errno == EINTR || errno == EAGAIN));
    return rc == 0;
  }

public:
  Tap() = default;
  Tap(const Tap&) = delete;
  Tap& operator=(const Tap&) = delete;
  ~Tap() { closeRing(); }
  void openRing()
  {
    const char* dir = std::getenv("OASIS_STATION_PLANES");
    if (!dir || !*dir)
      return;
    const auto generation = ns();
    name = std::string(dir) + "/frames-" + std::to_string(generation);
    int fd = open(name.c_str(), O_RDWR | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd < 0)
      throw std::runtime_error("Cannot create Station frame ring");
    void* data = MAP_FAILED;
    if (posix_fallocate(fd, 0, sizeof(Ring)) == 0)
      data = mmap(nullptr, sizeof(Ring), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (data == MAP_FAILED)
    {
      unlink(name.c_str());
      throw std::runtime_error("Cannot allocate Station frame ring");
    }
    ring = new (data) Ring{};
    ring->generation = generation;
    ring->version.store(Ring::magic);
  }
  void closeRing()
  {
    if (!ring)
      return;
    ring->closed.store(1);
    notify();
    unlink(name.c_str());
    munmap(ring, sizeof(Ring));
    ring = nullptr;
  }
  bool active() const { return ring; }
  void copy(Exposure e, int fd, const void* data)
  {
    e.ordinal = ++ring->ordinal;
    if (!e.sensor_ns || !e.complete_ns || !e.exposure_us || !e.format)
    {
      ++ring->failed;
      return;
    }
    Slot* slot = ring->reserve();
    if (!slot)
      return;
    e.version = 1;
    e.generation = ring->generation;
    e.pid = getpid();
    auto start = ns(CLOCK_THREAD_CPUTIME_ID);
    slot->image.e = e;
    bool ok = sync(fd, DMA_BUF_SYNC_START);
    if (ok)
    {
      ok = pack(slot->image, static_cast<const uint8_t*>(data));
      ok = sync(fd, DMA_BUF_SYNC_END) && ok;
    }
    if (!ok)
    {
      ++ring->failed;
      slot->state.store(0);
      return;
    }
    auto& out = slot->image.e;
    out.dropped = ring->dropped.load();
    out.failed = ring->failed.load();
    out.copy_cpu_ns = ns(CLOCK_THREAD_CPUTIME_ID) - start;
    out.ready_ns = ns();
    slot->state.store(2);
    notify();
  }
  void video(uint32_t sequence, int64_t start, int64_t encoded)
  {
    if (!ring)
      return;
    auto& v = ring->video[sequence % ring->video.size()];
    v.sequence = -1;
    v.start = start;
    v.encoded = encoded;
    v.published = ns();
    v.sequence = sequence;
  }
};
} // namespace station
