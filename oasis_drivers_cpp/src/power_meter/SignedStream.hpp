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
               const Sample& filtered) noexcept;

private:
  void Disconnect() noexcept;
  std::string m_path;
  int m_socket{-1};
  Clock::time_point m_retry{};
  Clock::time_point m_expiry{};
  unsigned m_slots{};
  unsigned long long m_sequence{};
};
} // namespace OASIS::PowerMeter
