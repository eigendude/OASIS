// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../planes.hpp"

#include <optional>
#include <vector>

namespace station::travel
{
// Private process-local evidence only. This is deliberately separate from
// the camera ring, optical record, contact protocol and supervisor input.
struct Sample
{
  static constexpr int cols = 96, rows = 96;
  Exposure e;
  Observation panel;
  int64_t lock;
  int x, y;
  std::array<uint8_t, cols * rows> luma;
};

// The caller supplies a positive lock revision only for a currently
// supported, stationary registration at this exact exposure. Zero withdraws.
std::optional<Sample> crop(const Image& image, const Observation& panel, int64_t lock) noexcept;

struct Motion
{
  Exposure from, to;
  Observation previous, current;
  int64_t lock;
  // Sensor pixels x0, y0, x1, y1, forward residual, return distance
  std::vector<std::array<double, 6>> features;
  // Same order as features, reverse patch errors and return pixel x,y
  std::vector<std::array<double, 3>> reverse;
  // Count before correspondence and occlusion checks
  size_t attempted;
  double dt_s, dx_px, scatter_m, displacement_m, velocity_mps;
  // Sensitivity to a shared displacement perturbation in metres, ordered
  // [displacement, velocity]. Absolute covariance remains unresolved.
  std::array<double, 4> scale_matrix;
};

class Tracker
{
public:
  std::optional<Motion> update(const std::optional<Sample>& sample);

private:
  std::optional<Sample> previous;
};

// Single producer (optical reader) and single consumer (analysis worker).
// Dropping one sample breaks the next pair, even if the sample was an
// explicit withdrawal or a duplicate with unchanged camera counters.
class Channel
{
public:
  // False means full. No waits, allocation or retained camera references.
  bool offer(const Image& image, const Observation& panel, int64_t lock) noexcept;
  // False means empty. A consumed sample can still yield no valid motion.
  bool poll(std::optional<Motion>& motion);

private:
  static_assert(std::atomic<bool>::is_always_lock_free);
  std::atomic<bool> ready{false};
  bool missed = false; // producer only
  bool cut = false; // handed over with the slot
  std::optional<Sample> slot;
  Tracker tracker; // consumer only
};
} // namespace station::travel
