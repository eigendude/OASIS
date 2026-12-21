/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <span>

#include <opencv2/core.hpp>

namespace OASIS::TRAIN
{
// Seconds on the ROS clock. V, A and W refer to the measured traction circuit.
struct Drive
{
  double time{}, duty{}, supply{}, volts{}, amps{}, watts{};
  bool meters{}; // Both power meters fresh and healthy
};

// A posterior or prediction along the surveyed loop, all units SI.
struct State
{
  double time{};
  // Preserve the exact source timestamp alongside floating point integration
  int64_t observedNs{};
  cv::Vec2d mean{}; // Unwrapped distance followed by signed speed
  cv::Matx22d cov{};
  uint8_t views{};
  cv::Point2f offset{}; // Falcon residual in pixels at observation
};

// Optional per-call diagnostics. The caller owns the integration buffer and
// copies any results it wants to keep before reusing the trace.
struct TrackerTrace
{
  // One integration interval, including the exact prior input if fresh
  struct Step
  {
    double start{}, duration{}; // ROS seconds and elapsed seconds
    std::optional<Drive> drive; // Empty if absent or expired at start
  };

  // Sequential scalar updates, first position (m), then velocity (m/s)
  struct Innovation
  {
    double residual{}; // Measurement minus prior, shortest arc for position
    double variance{}; // Prior plus measurement variance in squared axis units
    cv::Vec2d gain{}; // Change in [m, m/s] per unit innovation
  };

  // Query result or correction decision for this call
  enum class Event
  {
    UNAVAILABLE, // No supported prediction
    PREDICTED, // Read-only estimate
    REJECTED, // Invalid measurement, camera mask or time order
    CANDIDATE, // Remote match awaiting confirmation
    INITIALIZED, // First observation or no usable prior
    REACQUIRED, // Remote match confirmed
    CORRECTED // Normal update
  };

  explicit TrackerTrace(std::span<Step> buffer = {}) : steps(buffer) {}

  std::span<Step> steps{}; // Stores the first steps.size() intervals
  size_t count{}; // Total intervals, including any omitted tail
  Event event{Event::UNAVAILABLE};
  std::optional<State> last; // Last accepted fix preceding the operation
  std::optional<State> measurement; // Incoming observation on Correct only
  std::optional<State> prior; // Prediction before gating or inflation
  std::optional<Innovation> gate; // Position test before inflation, zero gain
  std::optional<Innovation> position, velocity; // Empty for unused axes
  std::optional<State> posterior; // Only when a correction is accepted
};

// Only corrections advance the stored trajectory. Predictions are independent
// reads, so out-of-order queries never change a subsequent filter update.
class Tracker
{
public:
  explicit Tracker(double length) : m_length(length) {}
  void Input(const Drive& drive);
  bool Correct(const State& observation, TrackerTrace* trace = nullptr);
  std::optional<State> At(double seconds, TrackerTrace* trace = nullptr) const;

private:
  State Propagate(State state, double time, TrackerTrace* trace) const;
  double m_length;
  std::deque<State> m_history;
  std::deque<Drive> m_inputs;
  std::optional<State> m_candidate;
};
} // namespace OASIS::TRAIN
