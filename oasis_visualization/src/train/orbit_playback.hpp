/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "scene.hpp"

#include <chrono>
#include <optional>

namespace OASIS::TRAIN
{
// Estimate at this image's exposure, with the last supporting observation
struct OrbitSample
{
  double rear; // Periodic rear contact distance from J0, m
  double speed; // Forward velocity along the rails, m/s
  std::chrono::nanoseconds observed; // Source clock, before prediction
};

// Steering for one frame only. Never published as a boxcar estimate.
struct OrbitFocus
{
  cv::Vec3d target; // Boxcar center on the surveyed chord, T0 metres
  cv::Vec3d nearTurn; // Center of the car at the Station apex, T0 metres
  double weight; // Unit framing gain, eased to zero at the live view
};

// Pick up the car every other lap and drift home on the return straight.
// Idle and manual turns stay on the steady clock.
class OrbitPlayback
{
public:
  using Time = std::chrono::steady_clock::time_point;
  using Stamp = std::chrono::nanoseconds;

  // Seconds per idle revolution, including both ramps
  static constexpr double DURATION = 16.;

  void SetHudOpen(bool open);
  bool Running() const { return m_start || m_shot || m_return; }
  void Start(Time now);
  // Cancel a virtual turn when the physical viewpoint changes
  void Live(Time now);

  // Equivalent orbit seconds, or no value for the live Kinect view
  std::optional<double> Update(Time now, bool registered);
  std::optional<double> Update(Time now,
                               bool registered,
                               const Scene& scene,
                               Stamp exposure,
                               std::optional<OrbitSample> sample,
                               bool followBoxcar = true);
  const std::optional<OrbitFocus>& Focus() const { return m_focus; }

private:
  struct Progress
  {
    Stamp frame, support; // Image and most recent observation on its clock
    double rear, speed; // Continuous route metres and filtered m/s
    double origin; // Initial rear position, reset at motion confirmation, m
    double next; // Unwrapped rear distance for the next shot, m
    bool moving{}; // Confirmed forward travel, independent of PWM
  };

  // Update only the presentation trajectory, including short visual gaps
  bool Advance(const Scene& scene, Stamp exposure, std::optional<OrbitSample> sample);

  bool m_open{};
  bool m_manual{};
  Time m_resume{Time::min()};
  std::optional<Time> m_start;
  std::optional<Progress> m_progress;
  std::optional<double> m_shot;
  std::optional<OrbitFocus> m_focus;
  std::optional<Time> m_return;
  double m_from{}; // Orbit seconds at the start of the return
  double m_gain{}; // Framing gain when a tracking turn loses support
  double m_homeProgress{}; // Fraction of the idle return completed
};
} // namespace OASIS::TRAIN
