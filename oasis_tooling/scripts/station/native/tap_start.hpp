// Copyright (C) 2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "tap_proof.hpp"

#include <algorithm>
#include <charconv>
#include <cstdlib>
#include <string_view>

#include <fcntl.h>
#include <linux/futex.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

namespace station
{
// This one-shot marker only allows a bounded startup delay. It never grants
// permission to use an observation or change a camera or actuator setting.
struct ReaderWindow
{
  int64_t retired = 0, deadline = 0;
  std::array<char, 32> nonce{};

  static ReaderWindow parse(std::string_view text, std::string_view boot, int64_t generation)
  {
    ReaderWindow w;
    if (boot.size() != 36 || text.size() < 80 || text.substr(0, 7) != "B ZERO " ||
        text.substr(7, 36) != boot || text[43] != ' ' || text[76] != ' ' || text.back() != '\n')
      return {};
    for (size_t i = 0; i < w.nonce.size(); ++i)
    {
      const char c = text[i + 44];
      if (!(('0' <= c && c <= '9') || ('a' <= c && c <= 'f')))
        return {};
      w.nonce[i] = c;
    }
    auto end = text.data() + text.size() - 1;
    auto a = std::from_chars(text.data() + 77, end, w.retired);
    if (a.ec != std::errc{} || a.ptr == end || *a.ptr != ' ' || text[77] == '0')
      return {};
    auto b = std::from_chars(a.ptr + 1, end, w.deadline);
    if (b.ec != std::errc{} || b.ptr != end || a.ptr[1] == '0' || w.retired <= 0 ||
        w.retired >= generation || generation >= w.deadline ||
        w.deadline - w.retired > 30000000000LL)
      return {};
    return w;
  }

  static ReaderWindow load(const char* path, uid_t owner, int64_t generation)
  {
    const int flags = O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC;
    int fd = open(path, flags);
    if (fd < 0)
      return {};
    struct stat s{};
    char text[128];
    const bool valid = fstat(fd, &s) == 0 && S_ISREG(s.st_mode) && s.st_uid == owner &&
                       (s.st_mode & 07777) == 0644 && s.st_nlink == 1 && s.st_size > 0 &&
                       s.st_size < int64_t(sizeof(text));
    auto n = valid ? read(fd, text, sizeof(text)) : -1;
    close(fd);
    if (!valid || n != s.st_size)
      return {};
    fd = open("/proc/sys/kernel/random/boot_id", flags);
    if (fd < 0)
      return {};
    char id[37];
    auto len = read(fd, id, sizeof(id));
    close(fd);
    if (len != 37 || id[36] != '\n')
      return {};
    return parse({text, size_t(n)}, {id, 36}, generation);
  }
};

// Only the private optical reader waits on this futex. Its loop starts
// *after* recording the timestamp used to skip old slots. A PID alone
// would not prove this. Do not increment the producer's wake counter.
inline ReaderStart rendezvous(Ring& ring, const ReaderWindow& window)
{
  const int64_t end = std::min<int64_t>(window.deadline, ns() + 950000000LL);
  while (ns() < end)
  {
    auto pid = ring.reader.load();
    if (ring.closed || ring.ordinal || ring.failed || ring.dropped || ring.wake)
      return {};
    if (pid > 0 && syscall(SYS_futex, &ring.wake, FUTEX_WAKE, 1, nullptr, nullptr, 0) == 1)
    {
      auto now = ns();
      if (now < end && ring.reader.load() == pid)
        return {pid, now};
      return {};
    }
    timespec pause{0, 5000000};
    nanosleep(&pause, nullptr);
  }
  return {};
}
} // namespace station
