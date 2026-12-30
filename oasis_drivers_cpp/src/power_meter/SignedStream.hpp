/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "Acs37800Device.hpp"

#include <chrono>
#include <string>

namespace OASIS::PowerMeter
{
/** \brief Link to the unchanged direct and filtered PowerMeterV3 messages */
struct MeterLink
{
  //! Reader epoch (system ns), scan and actual number of filter members
  std::uint64_t epoch{}, scan{}, count{};
  //! Linux parent, resolved adapter, mux and sensor addresses
  int parent{}, adapter{}, mux{}, address{};
};

/** \brief Optional 2A slot in a Station observer datagram */
struct MeterSlot
{
  //! Observer order and common V3 scan stamp in system ns
  std::uint64_t serial{};
  std::int64_t stamp{};
  //! Physical channel, monotonic brackets and system ns at start
  int channel{};
  std::int64_t start{}, wall{}, end{};
  //! 0 read, 1 skipped, 2 failed. Word is literal on success
  int result{};
  std::uint32_t word{};
  //! Original V3 quality and monotonic serialization start in ns
  Status status{};
  std::int64_t send{};
};

/** \brief Local v4, little endian, 24 header fields and five per transfer */
struct MeterPacket
{
  //! Twelve startup checks and at most eleven scan transfers
  std::array<std::uint64_t, 24 + 5 * (12 + 11)> words{};
  //! Actual packet length in words. Zero means invalid input
  std::size_t size{};
};

MeterPacket EncodeMeter(const Acs37800DeviceInfo& info,
                        const Acs37800Config& config,
                        const MeterLink& link,
                        const MeterSlot& slot) noexcept;

// Optional Linux local observer. Only the existing scan thread accesses
// the transport. No writer queue or waits on a diagnostic consumer.
class SignedStream
{
public:
  using Clock = std::chrono::steady_clock;
  SignedStream() = default;
  ~SignedStream();
  SignedStream(const SignedStream&) = delete;
  SignedStream& operator=(const SignedStream&) = delete;
  void Configure(std::string path);
  bool Enabled() const { return !m_path.empty(); }
  // Number of pairs requested by a live observer for this RMS period
  unsigned Slots() noexcept;
  // Read once if slack remains, then emit one bounded diagnostic record
  void Capture(IAcs37800Device& device,
               const Acs37800Config& config,
               int channel,
               std::int64_t stamp,
               unsigned slot,
               unsigned total,
               Clock::time_point cutoff,
               const Sample& raw,
               const Sample& filtered,
               MeterLink link = {}) noexcept;

private:
  void Disconnect() noexcept;
  std::string m_path;
  int m_socket{-1};
  Clock::time_point m_retry{};
  Clock::time_point m_expiry{};
  unsigned m_slots{};
  bool m_trace{};
  unsigned long long m_sequence{};
};
} // namespace OASIS::PowerMeter
