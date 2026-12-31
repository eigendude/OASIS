/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <array>
#include <chrono>
#include <optional>

namespace OASIS::Visualization
{
/** Normalized duty cycles [0, 1] in left, center, right pair order */
using Brightness = std::array<double, 3>;

/** Brightness pattern for an active panel */
enum class EstopMode
{
  // Pulse every verified line in phase
  Discovery,
  // Crossfade the outer pairs against the center
  Mapped,
  // Pulse both outer pairs together, then the center, with successive half-sines
  Helipad,
  // Sweep from left to right and back, blending adjacent pairs
  Sweep
};

/** Mutually exclusive results from processing a fresh voltage sample */
enum class TapGesture
{
  // No gesture completed on this sample
  None,
  // One confirmed press with no second press inside the window
  SingleTap,
  // Two confirmed presses with a confirmed release between them
  DoubleTap
};

struct EstopConfig
{
  // Seconds per full center/outer cycle, from HelipadEffect::kGuidancePeriodMs
  static constexpr double helipad_period_seconds{1.2};

  // Four 120 ms transitions per round trip, six 50 Hz frames per pair
  static constexpr double sweep_period_seconds{0.48};

  // Finite voltage below which a released sensor starts a press
  float press_volts{1.0F};

  // Finite voltage above which a held sensor starts release, above press_volts
  float release_volts{1.1F};

  // Nonnegative minimum continuous time beyond either voltage threshold
  std::chrono::milliseconds debounce{200};

  // Positive maximum sample age and gap between valid consecutive samples
  std::chrono::milliseconds stale_after{500};

  // Finite positive seconds for a full brightness cycle
  double period_seconds{2.0};
};

/** Sample-driven visual latch with a separately clocked animation */
class EstopVisualizer
{
public:
  using Time = std::chrono::steady_clock::time_point;
  explicit EstopVisualizer(EstopConfig config = {});

  /** Return each resolved gesture once. Both timestamps use monotonic time */
  TapGesture Update(float volts, Time sampled, Time now);
  /** Set the indication at a monotonic timestamp without simulating IR input */
  void SetActive(bool active, Time now);
  bool Active() const { return active_; }
  Brightness Render(Time now, EstopMode mode) const;
  Brightness Render(Time now, bool mapped) const;

private:
  bool ConfirmPress(float volts, Time sampled);
  Brightness RenderActive(Time now, EstopMode mode) const;

  EstopConfig config_;
  bool pressed_{false};
  bool active_{false};
  std::optional<Time> last_sample_;
  std::optional<Time> edge_start_;
  std::optional<Time> first_press_;
  Time animation_start_{};
  // Freeze the animation at this instant throughout a stop fade
  std::optional<Time> stopped_at_;
};
} // namespace OASIS::Visualization
