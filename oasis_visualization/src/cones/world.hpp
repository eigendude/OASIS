/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "association.hpp"
#include "world/lifecycle.hpp"

#include <deque>

namespace OASIS::CONES
{
inline constexpr std::array<const char*, 3> EYES = {"desk", "falcon", "hallway"};
struct Frame
{
  Exposure source; // Includes registration even if no cones are found
  cv::Vec3d mean; // Scene illumination proxy, BGR counts in [0,255]
  std::vector<Observation> observations; // Zero or more singleton proposals
};
struct Landmark
{
  std::array<int64_t, 3> absent{}; // Latest informative miss per eye or zero
  std::vector<Fix> recent; // Original measured candidates within the source window
  Fix fix; // Latest supported base, envelope, evidence and persistent ID
  WORLD::History<3> history; // Exposure and identity history for EYES
  std::array<std::optional<Observation>, 3> previous; // Last support per eye
  std::vector<cv::Vec3d> alternatives; // Best competing locations in T0 metres
  double match{}, margin{}, upper{}; // Correspondence logit and utility loss interval
  bool departureUsed{}; // Consume one loss at most once
  bool relocationChecked{}; // Do not renew a relocation with repeated support
  size_t competitors{}; // Number of feasible conflicting offers
};
class World
{
public:
  // One accepted frame per camera per exposure. Reject stale, conflicting
  // or repeated input without turning it into a missed detection.
  bool Push(Frame frame, int64_t now);
  void Advance(int64_t now, const NeuralModel& net, const Correspondence* head);
  void Restore(Fix fix, int64_t first, int64_t last);
  const auto& Landmarks() const { return landmarks; }
  const auto& Solution() const { return solution; }
  const auto& Shifts() const { return shifted; }

private:
  void Track(int64_t now);
  Map sources;
  std::array<std::optional<Frame>, 3> frames;
  std::vector<size_t> anchors;
  std::vector<Observation> rays;
  std::array<int64_t, 3> disrupted{}; // Start of correlated loss, exposure ns
  // Downsampled strong peaks, independent of the accepted assignment.
  struct Footprints
  {
    int64_t ns{};
    std::vector<cv::Point2d> points;
  };
  std::array<std::deque<Footprints>, 3> occupied;
  std::array<bool, 3> shifted{};
  std::vector<Landmark> landmarks;
  Association solution;
  uint64_t next{1};
  int64_t clock{};
  std::array<int64_t, 3> processed{};
  bool dirty{};
};
} // namespace OASIS::CONES
