/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "gpio/led_output.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#ifdef __linux__
#include <sched.h>
#endif

namespace OASIS::Visualization
{
LedOutput::LedOutput(GpioLines& gpio,
                     const std::vector<std::int64_t>& verified,
                     const std::vector<std::int64_t>& mapped)
  : gpio_(gpio)
{
  // The Pi 4 header exposes BCM offsets 0 through 27. Reserve the HAT ID,
  // I2C1, SPI0, I2C4/5 and serial-console pins on this installation
  for (const auto pin : verified)
    if (!((pin >= 4 && pin <= 6) || (pin >= 16 && pin <= 27)) ||
        std::count(verified.begin(), verified.end(), pin) != 1)
      throw std::invalid_argument("verified_gpios contains a reserved or duplicate BCM offset");

  if (!mapped.empty() && mapped.size() != group_masks_.size())
    throw std::invalid_argument("mapped_gpios must contain left, center and right GPIOs");

  const auto& selected = mapped.empty() ? verified : mapped;
  std::vector<unsigned int> offsets;
  for (std::size_t i = 0; i < selected.size(); ++i)
  {
    const auto pin = selected[i];
    if (std::find(verified.begin(), verified.end(), pin) == verified.end() ||
        std::count(selected.begin(), selected.end(), pin) != 1)
      throw std::invalid_argument("each mapped GPIO must be distinct and verified");
    offsets.push_back(static_cast<unsigned int>(pin));
    group_masks_[mapped.empty() ? 0 : i] |= std::uint64_t{1} << i;
  }
  if (offsets.empty())
    return;

  gpio_.Claim(offsets);
  try
  {
    worker_ = std::thread(&LedOutput::Run, this);
  }
  catch (...)
  {
    gpio_.Release();
    throw;
  }
}

LedOutput::~LedOutput()
{
  {
    std::lock_guard lock(mutex_);
    stopping_ = true;
  }
  wake_.notify_one();
  if (worker_.joinable())
    worker_.join();
}

void LedOutput::SetBrightness(Duty duty)
{
  for (const double value : duty)
    if (!std::isfinite(value) || value < 0.0 || value > 1.0)
      throw std::invalid_argument("LED duty must be in [0, 1]");

  std::lock_guard lock(mutex_);
  if (fault_)
    std::rethrow_exception(fault_);
  if (duty_ != duty)
  {
    duty_ = duty;
    wake_.notify_one();
  }
}

void LedOutput::Run() noexcept
{
#ifdef __linux__
  // Normal scheduling on AirLab can stretch a 5 ms cycle past 9 ms. Use
  // the lowest round-robin priority for this sleeping GPIO worker alone.
  // Unprivileged hosts can still run the carrier with normal scheduling.
  if (sched_getscheduler(0) == SCHED_OTHER)
  {
    sched_param pwm_priority{};
    pwm_priority.sched_priority = sched_get_priority_min(SCHED_RR);
    sched_setscheduler(0, SCHED_RR, &pwm_priority);
  }
#endif
  try
  {
    std::unique_lock lock(mutex_);
    while (!stopping_)
    {
      if (duty_ == Duty{})
      {
        gpio_.Write(0);
        wake_.wait(lock, [this] { return stopping_ || duty_ != Duty{}; });
        continue;
      }
      const auto frame = duty_;
      lock.unlock();
      Pulse(frame);
      lock.lock();
    }
  }
  catch (...)
  {
    std::lock_guard lock(mutex_);
    fault_ = std::current_exception();
  }
  // Attempt blackout even when an earlier GPIO write failed
  try
  {
    gpio_.Write(0);
  }
  catch (...)
  {
  }
  gpio_.Release();
}

void LedOutput::Pulse(const Duty& duty)
{
  using Clock = std::chrono::steady_clock;
  // Five milliseconds per carrier cycle gives 200 Hz software PWM
  constexpr auto period = std::chrono::milliseconds(5);
  const auto start = Clock::now();
  std::uint64_t bits = 0;
  for (std::size_t i = 0; i < duty.size(); ++i)
    if (duty[i] > 0.0)
      bits |= group_masks_[i];
  gpio_.Write(bits);

  // Equal deadlines share one bulk write so paired edges stay synchronous
  auto edges = duty;
  std::sort(edges.begin(), edges.end());
  const auto end = std::unique(edges.begin(), edges.end());
  for (auto it = edges.begin(); it != end; ++it)
  {
    if (*it <= 0.0 || *it >= 1.0)
      continue;
    std::uint64_t falling = 0;
    for (std::size_t i = 0; i < duty.size(); ++i)
      if (duty[i] == *it)
        falling |= group_masks_[i];
    if (falling)
    {
      std::this_thread::sleep_until(start + period * *it);
      bits &= ~falling;
      gpio_.Write(bits);
    }
  }
  std::this_thread::sleep_until(start + period);
}
} // namespace OASIS::Visualization
