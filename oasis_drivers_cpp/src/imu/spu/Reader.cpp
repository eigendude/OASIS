/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "Reader.hpp"

#include <utility>
#ifdef __APPLE__
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <set>

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/hid/IOHIDDevice.h>
#include <mach/mach_time.h>
#endif

namespace OASIS::SPU
{
Reader::Reader(std::string only, unsigned hz, bool inspectLid)
  : Reader(std::move(only), hz, inspectLid ? LidReports::Inspect : LidReports::Nominal)
{
}
Reader::Reader(std::string only, unsigned hz, LidReports reports)
  : m_thread(&Reader::Run, this, std::move(only), hz, reports)
{
}
Reader::~Reader()
{
  Stop();
}
void Reader::Stop()
{
  m_stop = true;
  if (m_thread.joinable())
    m_thread.join();
}
void Reader::Push(Report row)
{
  std::lock_guard lock(m_mutex);
  // Space for a burst from two high-rate devices during consumer stalls
  if (m_queue.size() >= 4096)
  {
    m_queue.pop_front();
    ++m_lost;
  }
  if (row.event == "input" && !row.status)
    m_activity[row.product] = std::chrono::steady_clock::now();
  else if (row.event == "remove" || row.event == "open")
    m_activity.erase(row.product);
  row.sequence = ++m_sequence;
  row.lost = m_lost;
  m_queue.push_back(std::move(row));
}
bool Reader::Receiving(const std::string& product, std::chrono::milliseconds limit)
{
  std::lock_guard lock(m_mutex);
  auto it = m_activity.find(product);
  return it != m_activity.end() && std::chrono::steady_clock::now() - it->second < limit;
}
std::deque<Report> Reader::Drain()
{
  std::deque<Report> rows;
  std::lock_guard lock(m_mutex);
  rows.swap(m_queue);
  return rows;
}
#ifdef __APPLE__
namespace
{
using namespace std::chrono;
const std::map<std::pair<int, int>, std::string> products{
    {{65280, 3}, "accel"}, {{65280, 9}, "gyro"},    {{65280, 255}, "wakehint"},
    {{65280, 4}, "als"},   {{32, 138}, "las"},      {{65292, 5}, "devmotion6"},
    {{65292, 1}, "cma"},   {{65280, 5}, "als-temp"}};

int Number(io_service_t service, CFStringRef key)
{
  auto value = IORegistryEntryCreateCFProperty(service, key, kCFAllocatorDefault, 0);
  int n = -1;
  if (value)
  {
    if (CFGetTypeID(value) == CFNumberGetTypeID())
      CFNumberGetValue(static_cast<CFNumberRef>(value), kCFNumberIntType, &n);
    CFRelease(value);
  }
  return n;
}

uint64_t Ns(uint64_t ticks)
{
  static const auto scale = []
  {
    mach_timebase_info_data_t t{};
    mach_timebase_info(&t);
    return t;
  }();
  return static_cast<__uint128_t>(ticks) * scale.numer / scale.denom;
}

struct Device
{
  IOHIDDeviceRef hid{}; // Owned on the worker run loop
  Report identity; // Immutable registration fields
  std::function<void(Report)> sink; // FIFO writer
  std::array<uint8_t, 1024> buffer{}; // Maximum wire report, bytes
  bool open{}, removed{}; // Open and physical removal state
  uint64_t start{}; // Earliest admissible tick after (re)open

  ~Device()
  {
    if (open)
    {
      IOHIDDeviceUnscheduleFromRunLoop(hid, CFRunLoopGetCurrent(), kCFRunLoopDefaultMode);
      IOHIDDeviceClose(hid, kIOHIDOptionsTypeNone);
    }
    if (hid)
      CFRelease(hid);
  }
  void Emit(const char* event,
            IOReturn status,
            uint32_t id = 0,
            const uint8_t* bytes = nullptr,
            CFIndex count = 0,
            uint64_t source = 0)
  {
    const auto before = mach_absolute_time();
    const auto wall = duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
    const auto after = mach_absolute_time();
    auto r = identity;
    r.event = event;
    r.receipt = before + (after - before) / 2;
    r.source = source;
    r.bracket = Ns(after - before);
    r.wall = wall;
    r.valid = source >= start && source <= r.receipt && source != 0 && status == kIOReturnSuccess;
    r.stamp = r.valid ? wall - static_cast<int64_t>(Ns(r.receipt - source)) : wall;
    r.status = status;
    r.id = id;
    if (count < 0 || count > static_cast<CFIndex>(buffer.size()) || (count && !bytes))
    {
      r.event = "error";
      r.valid = false;
      r.status = kIOReturnOverrun;
    }
    else if (count)
      r.data.assign(bytes, bytes + count);
    sink(std::move(r));
  }
  static void Input(void* context,
                    IOReturn result,
                    void*,
                    IOHIDReportType type,
                    uint32_t id,
                    uint8_t* bytes,
                    CFIndex size,
                    uint64_t stamp)
  {
    auto& self = *static_cast<Device*>(context);
    if (!self.removed && type == kIOHIDReportTypeInput)
      self.Emit(result ? "error" : "input", result, id, bytes, size, stamp);
  }
  static void Remove(void* context, IOReturn, void*)
  {
    static_cast<Device*>(context)->removed = true;
  }
};
} // namespace

void Reader::Run(const std::string& only, unsigned lidHz, LidReports reports)
{
  mach_timebase_info_data_t timebase{};
  mach_timebase_info(&timebase);
  std::map<uint64_t, std::unique_ptr<Device>> active;
  uint64_t generation = 0;
  auto scan = steady_clock::now();
  auto nextLid = scan;
  auto nextShell = scan;
  auto nextLight = scan;
  auto nextPower = scan;
  auto wall = system_clock::now();
  auto tick = mach_absolute_time();
  while (!m_stop)
  {
    const auto now = steady_clock::now();
    const auto current = system_clock::now();
    const auto next = mach_absolute_time();
    // A suspend, scheduling gap or clock step invalidates the time join.
    // 50 ms is below one Desk frame. Reopen on a one-second reader stall.
    const auto elapsed = duration_cast<nanoseconds>(current - wall).count();
    const bool reset = std::abs(elapsed - static_cast<int64_t>(Ns(next - tick))) > 50000000 ||
                       elapsed > 1000000000;
    tick = next;
    wall = current;
    for (auto it = active.begin(); it != active.end();)
    {
      if (reset || it->second->removed)
      {
        it->second->Emit("remove", 0);
        it = active.erase(it);
        scan = now;
      }
      else
        ++it;
    }
    if (now >= scan)
    {
      scan = now + seconds(3);
      io_iterator_t iterator{};
      const auto result = IOServiceGetMatchingServices(
          kIOMainPortDefault, IOServiceMatching("AppleSPUHIDDevice"), &iterator);
      std::set<std::string> found;
      std::set<std::string> owned;
      for (const auto& item : active)
        owned.insert(item.second->identity.product);
      if (result == kIOReturnSuccess)
      {
        while (auto service = IOIteratorNext(iterator))
        {
          uint64_t key{};
          auto match = products.find(
              {Number(service, CFSTR("PrimaryUsagePage")), Number(service, CFSTR("PrimaryUsage"))});
          if (!IORegistryEntryGetRegistryEntryID(service, &key) && match != products.end() &&
              (only.empty() || match->second == only) && found.insert(match->second).second &&
              !owned.contains(match->second) && !active.contains(key))
          {
            auto d = std::make_unique<Device>();
            d->sink = [this](Report r) { Push(std::move(r)); };
            d->identity.product = match->second;
            d->identity.registry = key;
            d->identity.generation = ++generation;
            d->identity.numer = timebase.numer;
            d->identity.denom = timebase.denom;
            d->start = mach_absolute_time();
            d->hid = IOHIDDeviceCreate(kCFAllocatorDefault, service);
            auto status =
                d->hid ? IOHIDDeviceOpen(d->hid, kIOHIDOptionsTypeNone) : kIOReturnNoDevice;
            auto property = IORegistryEntryCreateCFProperty(service, CFSTR("ReportDescriptor"),
                                                            kCFAllocatorDefault, 0);
            if (property && CFGetTypeID(property) == CFDataGetTypeID())
            {
              auto desc = static_cast<CFDataRef>(property);
              d->Emit("open", status, 0, CFDataGetBytePtr(desc), CFDataGetLength(desc));
            }
            else
              d->Emit("open", status);
            if (property)
              CFRelease(property);
            if (status == kIOReturnSuccess)
            {
              d->open = true;
              IOHIDDeviceRegisterRemovalCallback(d->hid, Device::Remove, d.get());
              IOHIDDeviceRegisterInputReportWithTimeStampCallback(
                  d->hid, d->buffer.data(), d->buffer.size(), Device::Input, d.get());
              IOHIDDeviceScheduleWithRunLoop(d->hid, CFRunLoopGetCurrent(), kCFRunLoopDefaultMode);
              active.emplace(key, std::move(d));
            }
          }
          IOObjectRelease(service);
        }
        IOObjectRelease(iterator);
      }
      for (const auto& item : products)
        if ((only.empty() || item.second == only) && !found.contains(item.second))
        {
          Device absent;
          absent.identity.product = item.second;
          absent.sink = [this](Report r) { Push(std::move(r)); };
          absent.Emit("unavailable", result ? result : kIOReturnNoDevice);
        }
    }
    // Legacy built-in ambient light. The scalar interface returns two
    // unsigned words, with no documented lux conversion or source clock.
    if ((only.empty() || only == "lmu") && now >= nextLight)
    {
      nextLight = now + seconds(1);
      auto service =
          IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("AppleLMUController"));
      if (service)
      {
        Device light;
        light.sink = [this](Report row) { Push(std::move(row)); };
        light.identity.product = "lmu";
        IORegistryEntryGetRegistryEntryID(service, &light.identity.registry);
        light.identity.numer = timebase.numer;
        light.identity.denom = timebase.denom;
        io_connect_t session{};
        auto status = IOServiceOpen(service, mach_task_self(), 0, &session);
        IOObjectRelease(service);
        uint64_t words[2]{};
        if (!status)
        {
          uint32_t n = 2;
          status = IOConnectCallScalarMethod(session, 0, nullptr, 0, words, &n);
          IOServiceClose(session);
          if (!status && n != 2)
            status = kIOReturnUnderrun;
        }
        light.Emit(status ? "error" : "poll", status, 0, reinterpret_cast<const uint8_t*>(words),
                   status ? 0 : sizeof(words));
      }
      else
        nextLight = now + seconds(30);
    }
    // Only the built-in battery service. Keep native numeric codes, since
    // even capacity units differ between the Intel and ARM laptops.
    if ((only.empty() || only == "battery") && now >= nextPower)
    {
      nextPower = now + seconds(5);
      auto service =
          IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("AppleSmartBattery"));
      if (service)
      {
        Device power;
        power.sink = [this](Report r) { Push(std::move(r)); };
        IORegistryEntryGetRegistryEntryID(service, &power.identity.registry);
        power.identity.numer = timebase.numer;
        power.identity.denom = timebase.denom;
        auto read = [&](const char* product, CFStringRef key, bool flag = false)
        {
          auto property = IORegistryEntryCreateCFProperty(service, key, kCFAllocatorDefault, 0);
          if (!property)
            return;
          power.identity.product = product;
          int64_t code{};
          if (flag && CFGetTypeID(property) == CFBooleanGetTypeID())
          {
            const uint8_t bit = CFBooleanGetValue(static_cast<CFBooleanRef>(property));
            power.Emit("poll", 0, 0, &bit, 1);
          }
          else if (!flag && CFGetTypeID(property) == CFNumberGetTypeID() &&
                   CFNumberGetValue(static_cast<CFNumberRef>(property), kCFNumberSInt64Type, &code))
            power.Emit("poll", 0, 0, reinterpret_cast<const uint8_t*>(&code), sizeof(code));
          else
            power.Emit("error", kIOReturnBadArgument);
          CFRelease(property);
        };
        read("external_power", CFSTR("ExternalConnected"), true);
        read("charging", CFSTR("IsCharging"), true);
        read("battery_voltage", CFSTR("Voltage"));
        read("battery_current", CFSTR("Amperage"));
        read("battery_instant", CFSTR("InstantAmperage"));
        read("battery_temperature", CFSTR("Temperature"));
        IOObjectRelease(service);
      }
      else
        nextPower = now + seconds(30);
    }
    if ((only.empty() || only == "clamshell") && now >= nextShell)
    {
      nextShell = now + seconds(1);
      auto root =
          IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("IOPMrootDomain"));
      if (root)
      {
        auto value = IORegistryEntryCreateCFProperty(root, CFSTR("AppleClamshellState"),
                                                     kCFAllocatorDefault, 0);
        if (value && CFGetTypeID(value) == CFBooleanGetTypeID())
        {
          Device shell;
          shell.sink = [this](Report r) { Push(std::move(r)); };
          shell.identity.product = "clamshell";
          IORegistryEntryGetRegistryEntryID(root, &shell.identity.registry);
          shell.identity.numer = timebase.numer;
          shell.identity.denom = timebase.denom;
          const uint8_t closed = CFBooleanGetValue(static_cast<CFBooleanRef>(value));
          shell.Emit("poll", 0, 0, &closed, 1);
        }
        if (value)
          CFRelease(value);
        IOObjectRelease(root);
      }
    }
    // LAS input ID 1. Keep polled values separate from timestamped reports.
    // Cap queries at 30 Hz without changing the system reporting frequency.
    if (lidHz && now >= nextLid)
    {
      const auto period = microseconds(1000000 / std::min(lidHz, 30u));
      nextLid += period;
      if (nextLid <= now)
        nextLid = now + period;
      for (auto& entry : active)
      {
        auto& device = *entry.second;
        if (device.identity.product != "las")
          continue;
        // Optional standalone descriptor investigation only. ID 6 is
        // output-only and must never be sent. Preserve successes and
        // failures separately without interpreting the vendor codes.
        for (uint8_t id : {1, 2, 3, 4, 5, 7, 8})
        {
          if (id != 1 && reports == LidReports::Nominal)
            break;
          if (reports == LidReports::Paired && id != 1 && id != 7)
            continue;
          uint8_t bytes[64] = {id};
          CFIndex n = sizeof(bytes);
          auto status = IOHIDDeviceGetReport(device.hid, kIOHIDReportTypeInput, id, bytes, &n);
          if (!status && (n < 0 || n > static_cast<CFIndex>(sizeof(bytes))))
            status = kIOReturnOverrun;
          device.Emit(status ? "error" : "poll", status, id, bytes, status ? 0 : n);
          if (status)
            nextLid = now + seconds(3);
        }
      }
    }
    // Wake at the earlier of the next requested poll and the shutdown
    // check. Restarting a full sleep after each poll undersamples LAS.
    double timeout = .025;
    if (lidHz)
      timeout = std::clamp(duration<double>(nextLid - steady_clock::now()).count(), .001, .025);
    // RunLoop returns immediately when there are no sources
    if (active.empty())
      std::this_thread::sleep_for(milliseconds(100));
    else
      CFRunLoopRunInMode(kCFRunLoopDefaultMode, timeout, false);
  }
}
#else
void Reader::Run(const std::string& only, unsigned, LidReports)
{
  Report r;
  r.product = only;
  r.event = "unavailable";
  Push(std::move(r));
}
#endif
} // namespace OASIS::SPU
