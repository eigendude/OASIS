// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "mailbox.hpp"

#include <ctime>
#include <memory>
#include <thread>

#include <sys/socket.h>
#include <unistd.h>

namespace station::optional
{
// Production-side attachment. A synchronous consumer callback borrows only
// private bytes. A producer must call released() once after each stage().
// The observer never owns a descriptor or waits for this extension.
class Attachment
{
public:
  using Consume = void (*)(void* context, void* mailbox, const Byte* image);

  // Construct before entering the authoritative loop. Failures leave the
  // optional path disabled. Consumer and context must outlive stop().
  Attachment(void* context, Consume consume) noexcept
  {
    try
    {
      if (!consume)
        return;
      memory.reset(new ::Tick[station_mail_size() / sizeof(::Tick)]{});
      station_mail_init(memory.get());
      if (::socketpair(AF_UNIX, SOCK_STREAM, 0, wake))
        return;
      thread = std::thread(
          [this, context, consume]
          {
            Byte signal;
            while (::recv(wake[1], &signal, 1, 0) == 1)
            {
              auto* m = memory.get();
              auto* frame = station_take(m);
              if (!frame)
                break;
              try
              {
                if (station_current(m, now()))
                  consume(context, m, frame);
              }
              catch (...)
              {
                station_retire(m);
                station_release(m);
                break;
              }
              station_release(m);
            }
            station_retire(memory.get());
            ::shutdown(wake[1], SHUT_RDWR);
          });
      enabled = true;
    }
    catch (...)
    {
      closeBoth();
    }
  }

  bool ready() const noexcept { return enabled; }

  static ::Tick now() noexcept
  {
    timespec t{};
    if (::clock_gettime(CLOCK_MONOTONIC, &t))
      return 0;
    return ::Tick(t.tv_sec) * 1000000000 + t.tv_nsec;
  }

  // The producer already holds a complete validated image and record.
  void stage(const void* im, const void* record, int mode, int first, ::Tick expires) noexcept
  {
    stageBytes(im, record, mode, first, expires, false);
  }

  // Producer bytes including the record. The optional tip layout requires
  // combined mode. Keep the same layout for the life of the attachment.
  int stageBytes(
      const void* im, const void* record, int mode, int first, ::Tick expires, bool tips) noexcept
  {
    if (!enabled)
      return 0;
    const int count =
        tips && mode == 3
            ? station_stage_tips(memory.get(), im, record, first, expires)
            : station_stage(memory.get(), im, record, tips ? 0 : mode, first, expires);
    staged = count > 0;
    return count;
  }

  void released() noexcept
  {
    if (!staged)
      return;
    staged = false;
    const Byte token = 1;
    if (station_publish(memory.get()) &&
        ::send(wake[0], &token, 1, MSG_DONTWAIT | MSG_NOSIGNAL) != 1)
    {
      station_retire(memory.get());
      enabled = false;
      ::shutdown(wake[0], SHUT_RDWR);
    }
  }

  // Retire before replacing a binding. Stop and join outside the reader.
  void withdraw() noexcept
  {
    if (memory)
      station_retire(memory.get());
  }
  void stop() noexcept
  {
    enabled = false;
    withdraw();
    if (wake[0] >= 0)
      ::shutdown(wake[0], SHUT_RDWR);
    if (thread.joinable())
      thread.join();
    closeBoth();
  }
  ~Attachment() { stop(); }

private:
  void closeBoth() noexcept
  {
    for (auto& fd : wake)
      if (fd >= 0)
      {
        ::close(fd);
        fd = -1;
      }
  }
  std::unique_ptr<::Tick[]> memory;
  std::thread thread;
  int wake[2]{-1, -1};
  bool enabled = false, staged = false;
};
} // namespace station::optional
