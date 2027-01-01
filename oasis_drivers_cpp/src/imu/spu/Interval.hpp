/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <chrono>
#include <cstdio>
#include <optional>
#include <string_view>
#include <thread>

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/hid/IOHIDKeys.h>
#include <sys/sysctl.h>

namespace OASIS::SPU
{
struct Entry
{
  io_service_t service{}; // Retained exact built-in driver, never an accessory
  Entry() = default;
  Entry(const Entry&) = delete;
  Entry& operator=(const Entry&) = delete;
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
    using namespace std::chrono;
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
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
  }
};

} // namespace OASIS::SPU
