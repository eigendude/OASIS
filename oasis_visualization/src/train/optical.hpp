/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "tracker.hpp"

#include <array>
#include <map>
#include <memory>
#include <span>
#include <vector>

namespace OASIS::TRAIN
{
// One independent image hypothesis, rear contact in metres on the survey
struct Peak
{
  double s{}; // Chainage, wrapped at the seam
  double scale{}; // Conditional local search scale in metres
  double score{}; // Appearance support, higher is better
  double shared{}; // Non-averaging registration allowance in metres
  double support{}; // Visible panel fraction or depth point count
};

// Projected rail volume at 12 mm intervals from J0, fractions in [0,1]
struct Slice
{
  double match{}, blocked{}, coverage{};
};
using Strip = std::vector<Slice>;

// One exposure with up to two mutually exclusive associations
struct OpticalEvent
{
  int64_t ns{}; // Original ROS image time, never arrival time
  uint8_t source{}; // Station 1, Hallway 2, Falcon 4 or metric depth 8
  std::array<Peak, 2> peaks{};
  int count{}; // Zero means an explicit miss
  int64_t from{}; // Start of optional LK pair, zero if absent
  double speed{}, speedScale{}; // Signed m/s and conditional spread, zero if absent
  int64_t receipt{}, decoded{}, done{}; // Host wall times in ns
  int64_t ready{}; // Pose and lens calibration joined
  size_t backlog{}; // Frames awaiting decode or calibration
  int support{}; // Inlier count for LK
  std::shared_ptr<const Strip> corridor; // Depth only, bounded by route length
};

// Replay uses integer event identities. Camera order breaks exact ties.
class OpticalHistory
{
public:
  // Optional local panel calibration. Pass the signed limits and fade
  // distance (m), then [intercept m, slope m/m, speed coefficient s]
  // for the central fit and each independent block deletion.
  explicit OpticalHistory(double length, std::span<const double> hallway = {});
  bool Insert(const OpticalEvent& event);
  std::optional<State> At(int64_t ns, const char** decision = nullptr) const;
  // Latest retained exposure, zero before initialization
  int64_t Latest() const { return m_log.empty() ? 0 : m_log.rbegin()->first.first; }
  size_t Size() const { return m_log.size(); }
  struct Result
  {
    std::optional<State> state; // Latest direct posterior, not advanced by misses
    std::optional<OpticalEvent> pending; // Possible relocation
    double residual{}, variance{}; // Pre-update innovation in m and m²
    double shared{}; // Registration envelope in metres
    double adjustment{}; // Modelled panel displacement in metres
    double sensitivity{}; // Largest block deletion effect in metres
    int64_t colorNs{}; // Last camera identification
    std::optional<double> priorRange; // Continuous occupied volume
    int64_t depthNs{}; // Last available range image
    std::shared_ptr<const Strip> corridor; // Shared across replay checkpoints
    double occupancy{}; // Support at the chosen RGB hypothesis
    const char* reason{"miss"};
    int selected{-1}; // Peak index, or no accepted observation
    bool winding{}; // Relative to initial branch, lost on relocation
    int64_t flowStart{}; // Start ns of flow used for this update
    std::array<int64_t, 4> last{}; // Most recent direct time per source
  };
  const Result* Find(int64_t ns, uint8_t source) const;

private:
  struct Entry
  {
    OpticalEvent event;
    Result result;
  };
  using Key = std::pair<int64_t, uint8_t>;
  Result Step(Result prior, const OpticalEvent& e) const;
  double m_length;
  cv::Vec3d m_domain{};
  std::vector<cv::Vec3d> m_fits;
  std::map<Key, Entry> m_log;
  Result m_base;
  Key m_cut{};
};
} // namespace OASIS::TRAIN
