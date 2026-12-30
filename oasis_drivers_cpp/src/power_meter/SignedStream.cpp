/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "SignedStream.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <utility>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace OASIS::PowerMeter
{
using namespace std::chrono_literals;

void SignedStream::Configure(std::string path)
{
  if (path.empty() || path.front() != '/' || path.size() >= sizeof(sockaddr_un::sun_path))
    throw std::invalid_argument("Expected absolute local signed meter socket path");
  m_path = std::move(path);
}

SignedStream::~SignedStream()
{
  Disconnect();
}
void SignedStream::Disconnect() noexcept
{
  if (m_socket >= 0)
    close(m_socket);
  m_socket = -1;
  m_slots = 0;
  m_expiry = {};
  m_retry = Clock::now() + 1s;
}

unsigned SignedStream::Slots() noexcept
{
  const auto now = Clock::now();
  if (!Enabled() || now < m_retry)
    return 0;
  if (m_socket < 0)
  {
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, m_path.c_str(), m_path.size() + 1);
#ifndef __linux__
    // Linux sequenced packets are unavailable in the portable ROS fixture
    return 0;
#else
    m_socket = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
#endif
    if (m_socket < 0 ||
        connect(m_socket, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0)
    {
      Disconnect();
      return 0;
    }
  }
  // Three native uint64 words (v3, slots, expiry). Absolute Linux CLOCK_MONOTONIC expiry
  // prevents a queued message from renewing an expired observation
  std::uint64_t request[3]{};
  auto n = recv(m_socket, request, sizeof(request), MSG_TRUNC | MSG_DONTWAIT);
  if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
    return now < m_expiry ? m_slots : 0;
  if (n != sizeof(request) || request[0] != 3 || request[1] > 12 || request[2] > INT64_MAX)
  {
    Disconnect();
    return 0;
  }
  auto until = Clock::time_point(std::chrono::nanoseconds(request[2]));
  if (until > now + 250ms || until <= now)
  {
    m_slots = 0;
    return 0;
  }
  m_expiry = until;
  m_slots = static_cast<unsigned>(request[1]);
  return m_slots;
}

void SignedStream::Capture(IAcs37800Device& device,
                           const Acs37800Config& config,
                           int channel,
                           std::int64_t stamp,
                           unsigned slot,
                           unsigned total,
                           Clock::time_point cutoff,
                           const Sample& raw,
                           const Sample& filtered) noexcept
{
  if (m_socket < 0)
    return;
  auto ns = [](auto t)
  {
    return static_cast<long long>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count());
  };
  Instantaneous value{};
  // 0 success, 1 skipped, 2 transport or decoder failure
  int result = 1;
  const auto start = Clock::now();
  const auto wall = std::chrono::system_clock::now();
  auto end = start;
  if (start < cutoff && start < m_expiry)
  {
    result = 2;
    try
    {
      const auto word = device.ReadInstantaneous();
      end = Clock::now();
      if (word)
      {
        value = DecodeInstantaneous(*word, config);
        result = 0;
      }
    }
    catch (...)
    {
      end = Clock::now();
    }
  }
  else
    end = Clock::now();
  const auto& info = device.GetInfo();
  char line[768];
  const int size = std::snprintf(
      line, sizeof(line),
      "3,%llu,%lld,%d,%u,%u,%lld,%lld,%lld,%d,%u,%d,%d,%.17g,%.17g,%d,%d,%d,%u,%u,%u,%u,%u,%d,%."
      "17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
      ++m_sequence, static_cast<long long>(stamp), channel, slot, total, ns(start), ns(wall),
      ns(end), result, value.word, value.icodes, value.vcodes, value.amperes, value.volts,
      value.current_valid, value.voltage_valid, info.valid, info.bank[0], info.bank[4],
      raw.raw_voltage_current_register, raw.raw_power_register, raw.raw_fault_register,
      static_cast<int>(filtered.status), raw.current, raw.voltage, raw.power, filtered.current,
      filtered.voltage, filtered.power);
  if (size <= 0 || size >= static_cast<int>(sizeof(line)) ||
      send(m_socket, line, size, MSG_DONTWAIT | MSG_NOSIGNAL) != size)
    Disconnect();
}
} // namespace OASIS::PowerMeter
