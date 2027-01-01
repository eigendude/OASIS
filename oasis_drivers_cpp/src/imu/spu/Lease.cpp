/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "Lease.hpp"

#include "Interval.hpp"

#include <charconv>
#include <csignal>

#include <mach-o/dyld.h>
#include <poll.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

extern char** environ;
namespace OASIS::SPU
{
namespace
{
int Period(std::string_view product)
{
  if (product == "accel" || product == "gyro")
    return 2500;
  if (product == "als-temp")
    return 1000000;
  return 0;
}

uint64_t Find(const std::string& product)
{
  io_iterator_t iter{};
  if (IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching("AppleSPUHIDDriver"),
                                   &iter))
    return 0;
  uint64_t selected{};
  while (auto item = IOIteratorNext(iter))
  {
    uint64_t id{};
    auto status = IORegistryEntryGetRegistryEntryID(item, &id);
    IOObjectRelease(item);
    Entry check;
    if (!status && check.Find(product, id))
    {
      if (selected)
      {
        selected = 0;
        break;
      }
      selected = id;
    }
  }
  IOObjectRelease(iter);
  return selected;
}
bool Receive(int fd, char expected, int timeout)
{
  pollfd p{fd, POLLIN, 0};
  char c{};
  return poll(&p, 1, timeout) > 0 && read(fd, &c, 1) == 1 && c == expected;
}
} // namespace

int Lease::Watch(const char* product, const char* identity)
{
  // No ROS initialization or privilege changes in this process.
  signal(SIGPIPE, SIG_IGN);
  signal(SIGTERM, SIG_IGN);
  signal(SIGHUP, SIG_IGN);
  signal(SIGINT, SIG_IGN);
  uint64_t id{};
  const auto end = identity + std::char_traits<char>::length(identity);
  auto parse = std::from_chars(identity, end, id);
  Entry driver;
  if (!getuid() || getuid() != geteuid() || !Period(product) || parse.ec != std::errc{} ||
      parse.ptr != end || !driver.Find(product, id) || driver.Interval() != 0 ||
      write(0, "R", 1) != 1 || !Receive(0, 'A', 3000))
    return 2;
  if (Receive(0, 'D', -1))
    return 0;
  return driver.Restore(Period(product), 0) ? 0 : 3;
}

struct Lease::Session
{
  Entry driver;
  pid_t pid{};
  int channel{-1};
  int period{};
  bool armed{};

  bool Start(std::string product)
  {
    period = Period(product);
    if (!getuid() || getuid() != geteuid() || !period)
      return false;
    auto id = Find(product);
    if (!id || !driver.Find(product, id) || driver.Interval() != 0)
      return false;
    char exe[4096]{};
    uint32_t n = sizeof(exe);
    int sockets[2];
    if (_NSGetExecutablePath(exe, &n) || socketpair(AF_UNIX, SOCK_STREAM, 0, sockets))
      return false;
    channel = sockets[1];
    int yes = 1;
    posix_spawn_file_actions_t actions{};
    posix_spawnattr_t attr{};
    auto value = std::to_string(id);
    char mode[] = "--spu-watch";
    char* args[]{exe, mode, product.data(), value.data(), nullptr};
    // No inherited ROS, sensor or other watchdog descriptors.
    bool spawned = false;
    if (!setsockopt(channel, SOL_SOCKET, SO_NOSIGPIPE, &yes, sizeof(yes)) &&
        !posix_spawn_file_actions_init(&actions))
    {
      if (!posix_spawnattr_init(&attr))
      {
        pid_t child{};
        if (!posix_spawn_file_actions_adddup2(&actions, sockets[0], STDIN_FILENO) &&
            !posix_spawn_file_actions_addinherit_np(&actions, STDERR_FILENO) &&
            !posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP | POSIX_SPAWN_CLOEXEC_DEFAULT) &&
            !posix_spawnattr_setpgroup(&attr, 0) &&
            !posix_spawn(&child, exe, &actions, &attr, args, environ))
        {
          pid = child;
          spawned = true;
        }
        posix_spawnattr_destroy(&attr);
      }
      posix_spawn_file_actions_destroy(&actions);
    }
    close(sockets[0]);
    if (!spawned || !Receive(channel, 'R', 3000) || driver.Interval() != 0 ||
        write(channel, "A", 1) != 1)
      return false;
    armed = true;
    std::fprintf(stderr, "SPU product=%s driver=%llu original_us=0 watchdog=%d\n", product.c_str(),
                 id, pid);
    return driver.Write(period, "activate");
  }
  ~Session()
  {
    if (armed && driver.Restore(period, 0))
      static_cast<void>(write(channel, "D", 1));
    if (channel >= 0)
      close(channel);
    if (pid > 0)
      while (waitpid(pid, nullptr, 0) < 0 && errno == EINTR)
      {
      }
  }
};
Lease::Lease(std::string name) : m_product(std::move(name))
{
}
Lease::~Lease() = default;
void Lease::Release()
{
  m_session.reset();
  m_silent = false;
}

void Lease::Check(bool receiving)
{
  if (m_session)
  {
    pollfd p{m_session->channel, POLLIN, 0};
    // Require two consecutive silent checks before releasing an
    // interval. Never wait for a second check after a watchdog exits.
    if (!poll(&p, 1, 0) && (receiving || !m_silent))
    {
      m_silent = !receiving;
      return;
    }
    Release();
    return;
  }
  // An already streaming device belongs to someone else even if it
  // advertises zero. Never take it over or restore its configuration.
  if (receiving)
    return;
  auto session = std::make_unique<Session>();
  if (session->Start(m_product))
    m_session = std::move(session);
}
} // namespace OASIS::SPU
