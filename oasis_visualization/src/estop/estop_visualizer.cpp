/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "estop/estop_visualizer.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace OASIS::Visualization
{
EstopVisualizer::EstopVisualizer(EstopConfig config) : config_(config)
{
  if (!std::isfinite(config.press_volts) || !std::isfinite(config.release_volts) ||
      config.press_volts >= config.release_volts)
    throw std::invalid_argument("release_volts must exceed press_volts and both must be finite");
  if (config.debounce.count() < 0 || config.stale_after.count() <= 0)
    throw std::invalid_argument("debounce_ms must be nonnegative and stale_after_ms positive");
  if (!std::isfinite(config.period_seconds) || config.period_seconds <= 0.0)
    throw std::invalid_argument("period_seconds must be finite and positive");
}

TapGesture EstopVisualizer::Update(float volts, Time sampled, Time now)
{
  if (!std::isfinite(volts) || sampled > now || now - sampled > config_.stale_after ||
      (last_sample_ && sampled <= *last_sample_))
    return TapGesture::None;

  if (last_sample_ && sampled - *last_sample_ > config_.stale_after)
  {
    edge_start_.reset();
    first_press_.reset();
  }
  last_sample_ = sampled;

  // Maximum separation of confirmed presses, including the measured 304 ms
  constexpr auto double_tap_window = std::chrono::milliseconds(350);
  const bool press = ConfirmPress(volts, sampled);
  TapGesture gesture = TapGesture::None;
  if (first_press_)
  {
    const auto elapsed = sampled - *first_press_;
    if (press && elapsed <= double_tap_window)
    {
      first_press_.reset();
      return TapGesture::DoubleTap;
    }
    if (elapsed >= double_tap_window)
    {
      first_press_.reset();
      SetActive(!active_, now);
      gesture = TapGesture::SingleTap;
    }
  }
  if (press)
    first_press_ = sampled;
  return gesture;
}

bool EstopVisualizer::ConfirmPress(float volts, Time sampled)
{
  const bool crossing = pressed_ ? volts > config_.release_volts : volts < config_.press_volts;
  if (!crossing)
  {
    edge_start_.reset();
    return false;
  }

  if (!edge_start_)
    edge_start_ = sampled;
  if (sampled - *edge_start_ < config_.debounce)
    return false;

  edge_start_.reset();
  pressed_ = !pressed_;
  return pressed_;
}

void EstopVisualizer::SetActive(bool active, Time now)
{
  if (active == active_)
    return;
  active_ = active;
  if (active)
    animation_start_ = now;
  else
    stopped_at_ = now;
}

Brightness EstopVisualizer::Render(Time now, bool mapped) const
{
  return Render(now, mapped ? EstopMode::Mapped : EstopMode::Discovery);
}

Brightness EstopVisualizer::Render(Time now, EstopMode mode) const
{
  if (now < animation_start_)
    return {};
  if (active_)
    return RenderActive(now, mode);

  // Fade the last visible frame linearly over the MCU's landed fade time
  constexpr auto fade_duration = std::chrono::milliseconds(200);
  if ((mode != EstopMode::Helipad && mode != EstopMode::Sweep) || !stopped_at_ ||
      now < *stopped_at_ || now - *stopped_at_ >= fade_duration)
    return {};

  const std::chrono::duration<double> elapsed = now - *stopped_at_;
  const double remaining = 1.0 - elapsed / fade_duration;
  auto duty = RenderActive(*stopped_at_, mode);
  for (double& level : duty)
    level *= remaining;
  return duty;
}

Brightness EstopVisualizer::RenderActive(Time now, EstopMode mode) const
{
  const std::chrono::duration<double> elapsed = now - animation_start_;

  // Fraction of a revolution, reduced before converting to radians
  const double phase = std::fmod(elapsed.count(), config_.period_seconds) / config_.period_seconds;

  if (mode == EstopMode::Sweep)
  {
    // Four pair spacings per cycle. The triangular position moves from
    // left (-1) to right (+1) and back, sharing one pair's duty with center.
    const double position = 1.0 - 4.0 * std::abs(phase - 0.5);
    return {std::max(0.0, -position), 1.0 - std::abs(position), std::max(0.0, position)};
  }

  // Two pi radians per full center/outer cycle
  const double radians_per_cycle = 2.0 * std::acos(-1.0);
  if (mode == EstopMode::Helipad)
  {
    // Each half-cycle traverses [0, pi) locally, as in the MCU's
    // EffectPrimitives::ComputeAlternatingHalfSine
    const bool outer = phase < 0.5;
    const double pulse = std::sin(radians_per_cycle * (outer ? phase : phase - 0.5));
    return outer ? Brightness{pulse, 0.0, pulse} : Brightness{0.0, pulse, 0.0};
  }

  // Shift and halve cosine to span [0, 1]
  const double outer = (1.0 - std::cos(radians_per_cycle * phase)) * 0.5;
  return {outer, mode == EstopMode::Mapped ? 1.0 - outer : outer, outer};
}
} // namespace OASIS::Visualization
