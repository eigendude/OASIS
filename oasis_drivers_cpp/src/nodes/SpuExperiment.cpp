/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

// Standalone research tool. No ROS, no sensor power or reporting-state
// writes and no matching by name alone. Never run in a driver launch.
#include "imu/spu/Reader.hpp"

#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <optional>
#include <string_view>
#include <thread>

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/hid/IOHIDKeys.h>
#include <mach-o/dyld.h>
#include <poll.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/sysctl.h>
#include <sys/wait.h>
#include <unistd.h>

extern char** environ;

namespace
{
using namespace std::chrono;
volatile sig_atomic_t interrupted{};
void Stop(int)
{
  interrupted = 1;
}

template<class T>
bool Parse(std::string_view token, T& n)
{
  const auto end = token.data() + token.size();
  auto result = std::from_chars(token.data(), end, n);
  return result.ec == std::errc{} && result.ptr == end;
}

struct Entry
{
  io_service_t service{};
  ~Entry()
  {
    if (service)
      IOObjectRelease(service);
  }

  bool Is(CFStringRef key, CFTypeRef expected) const
  {
    auto value = IORegistryEntryCreateCFProperty(service, key, nullptr, 0);
    bool ok = value && CFEqual(value, expected);
    if (value)
      CFRelease(value);
    return ok;
  }
  std::optional<int> Number(CFStringRef key) const
  {
    auto value = IORegistryEntryCreateCFProperty(service, key, nullptr, 0);
    if (!value)
      return {};
    int v{};
    bool ok = CFGetTypeID(value) == CFNumberGetTypeID() &&
              CFNumberGetValue(static_cast<CFNumberRef>(value), kCFNumberIntType, &v);
    CFRelease(value);
    if (!ok)
      return {};
    return v;
  }
  bool Find(std::string_view product, uint64_t id)
  {
    char model[128]{};
    size_t n = sizeof(model);
    if (sysctlbyname("hw.model", model, &n, nullptr, 0) || std::string_view(model) != "Mac14,9")
      return false;
    service = IOServiceGetMatchingService(kIOMainPortDefault, IORegistryEntryIDMatching(id));
    if (!service || !IOObjectConformsTo(service, "AppleSPUHIDDriver") ||
        !Is(CFSTR("Built-In"), kCFBooleanTrue) || !Is(CFSTR("Transport"), CFSTR("SPU")))
      return false;
    const auto page = Number(CFSTR("PrimaryUsagePage")), usage = Number(CFSTR("PrimaryUsage"));
    return (product == "accel" && page == 65280 && usage == 3 &&
            Is(CFSTR("Product"), CFSTR("accel"))) ||
           (product == "gyro" && page == 65280 && usage == 9 &&
            Is(CFSTR("Product"), CFSTR("gyro"))) ||
           (product == "als-temp" && page == 65280 && usage == 5 &&
            Is(CFSTR("Product"), CFSTR("als-temp"))) ||
           (product == "devmotion6" && page == 65292 && usage == 5 &&
            Is(CFSTR("Product"), CFSTR("devmotion6")));
  }
  std::optional<int> Interval() const { return Number(CFSTR(kIOHIDReportIntervalKey)); }
  bool Write(int us, const char* phase) const
  {
    auto number = CFNumberCreate(nullptr, kCFNumberIntType, &us);
    if (!number)
      return false;
    auto rc = IORegistryEntrySetCFProperty(service, CFSTR(kIOHIDReportIntervalKey), number);
    CFRelease(number);
    auto actual = Interval();
    std::fprintf(stderr, "%lld %s requested_us=%d rc=0x%x visible_us=%d\n",
                 static_cast<long long>(
                     duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count()),
                 phase, us, unsigned(rc), actual.value_or(-1));
    return rc == KERN_SUCCESS;
  }
  bool Restore(int requested, int original) const
  {
    // Some drivers never mirror the effective interval into the registry.
    // Replay the captured value even when readback appeared unchanged.
    for (int i = 0; i < 3; ++i)
    {
      auto current = Interval();
      if (current != original && current != requested)
      {
        std::fprintf(stderr, "Unknown state or another writer, refusing overwrite\n");
        return false;
      }
      if (Write(original, "restore") && Interval() == original)
        return true;
      std::this_thread::sleep_for(milliseconds(20));
    }
    return false;
  }
};

// Start a second copy before touching hardware. Arm only after the parent
// has saved and rechecked a readable zero interval. EOF after arming means
// the writer exited without confirming cleanup. Do not depend on signals.
int Watch(const Entry& device, int interval, int seconds, int original)
{
  char c{};
  pollfd in{STDIN_FILENO, POLLIN, 0};
  if (device.Interval() != original || write(0, "R", 1) != 1)
    return 1;
  if (poll(&in, 1, 3000) <= 0 || read(0, &c, 1) != 1 || c != 'A')
    return 1;
  if (poll(&in, 1, seconds * 1000 + 1500) > 0 && read(0, &c, 1) == 1 && c == 'D')
    return 0;
  return device.Restore(interval, original) ? 0 : 1;
}
} // namespace

int main(int argc, char** argv)
{
  uint64_t id{};
  int hz{}, duration{};
  if ((argc != 5 && argc != 6) || !Parse(argv[2], id) || !id || !Parse(argv[3], hz) ||
      (std::string_view(argv[1]) == "als-temp"
           ? hz != 1
           : (hz != 50 && hz != 100 && hz != 200 && hz != 400 && hz != 800 &&
              !(hz == 125 && std::string_view(argv[1]) == "devmotion6"))) ||
      !Parse(argv[4], duration) || duration < 1 || duration > 180 || getuid() == 0 ||
      getuid() != geteuid())
    return 2;
  signal(SIGPIPE, SIG_IGN);
  signal(SIGINT, Stop);
  signal(SIGTERM, Stop);
  signal(SIGHUP, Stop);
  Entry device;
  if (!device.Find(argv[1], id))
    return 3;
  int interval = 1000000 / hz;
  if (argc == 6)
  {
    if (std::string_view(argv[5]) != "watch" || isatty(0))
      return 2;
    auto saved = device.Interval();
    if (saved != 0)
      return 4;
    return Watch(device, interval, duration, *saved);
  }
  // Registry readback alone did not reveal a streaming client. Refuse
  // an already reporting device even when the driver still shows zero.
  OASIS::SPU::Reader monitor(argv[1]);
  for (int i = 0; i < 100 && !interrupted; ++i)
    std::this_thread::sleep_for(milliseconds(10));
  bool opened = false;
  for (const auto& row : monitor.Drain())
  {
    if (row.status || row.event != "open" || opened)
      return 4;
    opened = true;
  }
  if (!opened || interrupted)
    return 4;
  auto original = device.Interval();
  if (original != 0)
    return 4;
  std::fprintf(stderr, "product=%s driver=%llu original_us=%d uid=%d\n", argv[1], id, *original,
               getuid());
  char path[4096]{};
  uint32_t size = sizeof(path);
  int p[2]{};
  if (_NSGetExecutablePath(path, &size) || socketpair(AF_UNIX, SOCK_STREAM, 0, p) != 0)
    return 5;
  posix_spawn_file_actions_t actions;
  posix_spawnattr_t attr;
  if (posix_spawn_file_actions_init(&actions) || posix_spawnattr_init(&attr) ||
      posix_spawn_file_actions_adddup2(&actions, p[0], STDIN_FILENO) ||
      posix_spawn_file_actions_addclose(&actions, p[1]) ||
      posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP) || posix_spawnattr_setpgroup(&attr, 0))
    return 5;
  char mode[] = "watch";
  char* args[]{path, argv[1], argv[2], argv[3], argv[4], mode, nullptr};
  pid_t child{};
  if (posix_spawn(&child, path, &actions, &attr, args, environ))
    return 5;
  posix_spawn_file_actions_destroy(&actions);
  posix_spawnattr_destroy(&attr);
  close(p[0]);
  pollfd ready{p[1], POLLIN, 0};
  char hello{};
  bool armed = poll(&ready, 1, 3000) > 0 && read(p[1], &hello, 1) == 1 && hello == 'R' &&
               !interrupted && device.Interval() == original && write(p[1], "A", 1) == 1;
  bool ok = false;
  if (armed)
  {
    const auto end = steady_clock::now() + seconds(duration);
    ok = device.Write(interval, "activate");
    while (ok && !interrupted && steady_clock::now() < end)
      std::this_thread::sleep_for(milliseconds(10));
    if (device.Restore(interval, *original))
      static_cast<void>(write(p[1], "D", 1));
    else
      ok = false;
  }
  close(p[1]);
  int status{};
  while (waitpid(child, &status, 0) < 0)
    if (errno != EINTR)
      return 6;
  return ok && WIFEXITED(status) && WEXITSTATUS(status) == 0 && !interrupted ? 0 : 7;
}
