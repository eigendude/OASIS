/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <array>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace OASIS::Visualization
{
/** Bulk GPIO access. Bit i addresses the ith offset in the request */
class GpioLines
{
public:
  virtual ~GpioLines() = default;
  // Claim all offsets atomically, initially off, or throw with none claimed
  virtual void Claim(const std::vector<unsigned int>& offsets) = 0;
  virtual void Write(std::uint64_t bits) = 0;
  virtual void Release() noexcept = 0;
};

/** Opens the AirLab's BCM2711 GPIO controller on first claim */
std::unique_ptr<GpioLines> MakeBcmGpioLines();

/** Drives only verified lines, synchronously in discovery or by mapped pair */
class LedOutput
{
public:
  // mapped is empty for discovery or contains left, center, right BCM offsets
  LedOutput(GpioLines& gpio,
            const std::vector<std::int64_t>& verified,
            const std::vector<std::int64_t>& mapped);
  ~LedOutput();
  // Left, center and right duty fractions, each in [0, 1]
  using Duty = std::array<double, 3>;
  void SetBrightness(Duty duty);

private:
  void Run() noexcept;
  void Pulse(const Duty& duty);

  GpioLines& gpio_;
  std::array<std::uint64_t, 3> group_masks_{};
  std::mutex mutex_;
  std::condition_variable wake_;
  Duty duty_{};
  bool stopping_{false};
  std::exception_ptr fault_;
  std::thread worker_;
};
} // namespace OASIS::Visualization
