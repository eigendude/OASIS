/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace OASIS::SPU
{
// Registry identity, input bytes and correlated clocks survive recording
struct Report
{
  std::string product, event; // Product label and lifecycle or input event
  uint64_t registry{}, generation{}; // Service and open lifetime
  uint64_t sequence{}, lost{}; // Global event index and cumulative FIFO losses
  uint32_t status{}, id{}; // IOReturn bits and HID report ID
  uint64_t source{}, receipt{}; // Mach absolute ticks, zero source if absent
  uint32_t numer{}, denom{}; // Tick period in ns as a ratio
  int64_t wall{}, stamp{}; // Unix receipt and mapped sample ns
  uint64_t bracket{}; // Clock correlation interval width, ns
  bool valid{}; // Source mapped into this wake interval
  std::vector<uint8_t> data; // Original report or descriptor on open
};

enum class LidReports
{
  Nominal,
  Paired,
  Inspect
};

// One run loop owns all devices. No system reporting properties are set.
class Reader
{
public:
  explicit Reader(std::string only = {}, unsigned lidHz = 0, bool inspectLid = false);
  Reader(std::string only, unsigned lidHz, LidReports reports);
  ~Reader();
  Reader(const Reader&) = delete;
  Reader& operator=(const Reader&) = delete;
  std::deque<Report> Drain();
  void Stop();
  // Check at HID arrival, independent of wall time, consumer backlog and drains.
  bool Receiving(const std::string& product, std::chrono::milliseconds limit);

private:
  void Run(const std::string& only, unsigned lidHz, LidReports reports);
  void Push(Report report);
  std::atomic<bool> m_stop{};
  std::mutex m_mutex;
  std::deque<Report> m_queue;
  std::map<std::string, std::chrono::steady_clock::time_point> m_activity;
  uint64_t m_sequence{}, m_lost{};
  std::thread m_thread;
};
} // namespace OASIS::SPU
