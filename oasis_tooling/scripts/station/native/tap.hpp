// Copyright (C) 2026-2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "tap_start.hpp"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <stdexcept>
#include <string>

#include <fcntl.h>
#include <linux/dma-buf.h>
#include <linux/futex.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>
namespace station
{
// One mapping per camera start. The reader holds no DMA or request reference.
class Tap
{
  CopyDiagnostics diagnostics;
  Ring* ring = nullptr;
  CopyProof* proof = nullptr;
  std::string name, proofName;
  ReaderStart initial;

  template<typename T>
  static T* create(const std::string& path, struct stat& info)
  {
    int fd = open(path.c_str(), O_RDWR | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd < 0)
      throw std::runtime_error("Cannot create Station mapping");
    void* data = MAP_FAILED;
    if (posix_fallocate(fd, 0, sizeof(T)) == 0 && fstat(fd, &info) == 0)
      data = mmap(nullptr, sizeof(T), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (data == MAP_FAILED)
    {
      unlink(path.c_str());
      throw std::runtime_error("Cannot allocate Station mapping");
    }
    return new (data) T{};
  }

  void notify()
  {
    ring->wake.fetch_add(1);
    syscall(SYS_futex, &ring->wake, FUTEX_WAKE, 1, nullptr, nullptr, 0);
  }
  static int sync(int fd, uint64_t op)
  {
    dma_buf_sync s{DMA_BUF_SYNC_READ | op};
    int rc;
    do
    {
      rc = ioctl(fd, DMA_BUF_IOCTL_SYNC, &s);
    } while (rc < 0 && (errno == EINTR || errno == EAGAIN));
    return rc == 0 ? 0 : (rc < 0 ? errno : EIO);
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
    proofName = std::string(dir) + "/proof-" + std::to_string(generation);
    struct stat frames{}, sidecar{};
    // stream.py discovers frames-* immediately. Publish only an initialized ring.
    auto staging = std::string(dir) + "/pending-" + std::to_string(generation);
    ring = create<Ring>(staging, frames);
    try
    {
      proof = create<CopyProof>(proofName, sidecar);
    }
    catch (...)
    {
      unlink(staging.c_str());
      munmap(ring, sizeof(Ring));
      ring = nullptr;
      throw;
    }
    diagnostics.reset();
    proof->identify(generation, getpid(), frames.st_dev, frames.st_ino);
    ring->generation = generation;
    ring->version.store(Ring::magic);
    if (renameat2(AT_FDCWD, staging.c_str(), AT_FDCWD, name.c_str(), RENAME_NOREPLACE) != 0)
    {
      name.swap(staging);
      closeRing();
      throw std::runtime_error("Cannot publish Station frame ring");
    }
    initial = {};
    const char* view = std::getenv("OASIS_CAMERA_VIEW");
    if (view && std::string_view(view) == "camera26r")
    {
      const char* path = "/run/oasis-camera26r.once";
      auto window = ReaderWindow::load(path, 0, generation);
      if (window.deadline)
      {
        auto ready = rendezvous(*ring, window);
        auto current = ReaderWindow::load(path, 0, generation);
        if (current.retired == window.retired && current.deadline == window.deadline &&
            current.nonce == window.nonce && ns() < window.deadline)
          initial = ready;
      }
    }
  }
  void closeRing()
  {
    if (!ring)
      return;
    proof->closed.store(1);
    unlink(proofName.c_str());
    munmap(proof, sizeof(CopyProof));
    proof = nullptr;
    ring->closed.store(1);
    notify();
    unlink(name.c_str());
    munmap(ring, sizeof(Ring));
    ring = nullptr;
  }
  bool active() const { return ring; }
  const CopyDiagnostics& copyDiagnostics() const { return diagnostics; }
  CopyResult copy(Exposure e, int fd, const void* data, FrameStatus status = FrameStatus::Success)
  {
    auto reader = ring->reader.load();
    const auto result = diagnostics.copy(
        *ring, e, data, [fd](bool begin)
        { return sync(fd, begin ? DMA_BUF_SYNC_START : DMA_BUF_SYNC_END); }, status);
    proof->record(e, result, initial, reader);
    if (result.copied())
      notify();
    return result;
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
