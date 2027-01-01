/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "motion.hpp"

#include <array>
#include <map>
#include <memory>
#include <span>
#include <vector>

namespace OASIS::TRAIN
{
// Minimum resolved fraction for an independent stripe (eight of twelve columns)
inline constexpr double FULL_PANEL = 8. / 12.;

// One independent image hypothesis, rear contact in metres on the survey
struct Peak
{
  double s{}; // Chainage, wrapped at the seam
  double scale{}; // Conditional local search scale in metres
  double score{}; // Appearance support, higher is better
  double shared{}; // Shared projection and hidden-body allowance in metres
  double support{}; // Resolved panel fraction or depth point count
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
  uint8_t source{}; // Station 1, Hallway 2, Falcon 4, metric depth 8 or Desk 16
  std::array<Peak, 2> peaks{};
  int count{}; // Zero means an explicit miss
  int64_t from{}; // Start of optional LK pair, zero if absent
  double speed{}, speedScale{}; // Signed m/s and conditional spread, zero if absent
  int64_t receipt{}, decoded{}, done{}; // Host wall times in ns
  int64_t ready{}; // Pose and lens calibration joined
  size_t backlog{}; // Frames awaiting decode or calibration
  int support{}; // Inlier count for LK
  bool provisional{}; // Desk or Falcon pixels scored before exact registration
  std::shared_ptr<const Strip> corridor; // Depth only, bounded by route length
};

// Replay uses integer event identities. Camera order breaks exact ties.
class OpticalHistory
{
public:
  // Optional local panel calibration. Pass the signed limits and fade
  // distance (m), then [intercept m, slope m/m, speed coefficient s]
  // for the central fit and each independent block deletion.
  explicit OpticalHistory(double length,
                          std::span<const double> hallway = {},
                          std::shared_ptr<const OpticalMotion> motion = {},
                          bool independentDepth = false,
                          bool partialPanels = false);
  const OpticalMotion& Motion() const
  {
    if (m_motion)
      return *m_motion;
    return OpticalBaseline;
  }
  bool Insert(const OpticalEvent& event);
  // Remove only an unconfirmed entry. Unlike an exact miss this leaves
  // no observation at that time and permits a later exact insertion.
  bool Retract(int64_t ns, uint8_t source);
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
    double measurementVariance{}; // Raw peak, shared and fragment variance in m²
    double robustWeight{1.}; // Inverse Huber measurement variance multiplier
    // A proposal is not yet a position measurement. These fields must
    // rewind with the filter, including misses between confirmations.
    int rangeCount{};
    int64_t anchorNs{}; // Last accepted exposure with full support
    int64_t colorNs{}; // Last camera identification
    std::optional<double> priorRange; // Continuous occupied volume
    int64_t depthNs{}; // Last available range image
    std::shared_ptr<const Strip> corridor; // Shared across replay checkpoints
    double occupancy{}; // Support at the chosen RGB hypothesis
    const char* reason{"miss"};
    int selected{-1}; // Peak index, or no accepted observation
    int64_t segmentNs{}; // First exposure of this identity, in ns
    bool winding{}; // Relative to initial branch, lost on relocation
    int64_t flowStart{}; // Start ns of flow used for this update
    // A fragment cannot establish the reference for other cameras
    struct Match
    {
      double detail{}; // Conditional variance in m², zero without full support
      double marginal{}; // Detail plus squared registration allowance in m²
      bool repeated{}; // Consecutive full matches within the recent-view window
    };
    std::array<Match, 5> matches{}; // Same source indices as last
    std::array<int64_t, 5> last{}; // Most recent direct time per source
  };
  const Result* Find(int64_t ns, uint8_t source) const;

private:
  friend class OpticalSmoother;
  friend class NativeHistory;
  friend class StationShadow;
  friend class StationTrack;
  // Three seconds covers a 1.545 s host stall plus delayed tag registration.
  // 474 entries allow five 30 Hz streams and 24 simultaneous arrivals.
  static constexpr int64_t LAG = 3000000000LL;
  static constexpr size_t CAP = 474;

  // Only the Station owners can request a reversible Station contribution
  bool Store(const OpticalEvent& event);
  struct Entry
  {
    OpticalEvent event;
    Result result;
  };
  using Key = std::pair<int64_t, uint8_t>;
  Result Step(Result prior, const OpticalEvent& e) const;
  double m_length;
  bool m_independentDepth; // Source 8 supplies changed-shell hypotheses
  bool m_partialPanels; // Shadow only, never weakens cold acquisition
  std::shared_ptr<const OpticalMotion> m_motion;
  cv::Vec3d m_domain{};
  std::vector<cv::Vec3d> m_fits;
  using Log = std::map<Key, Entry>;
  void Replay(Log::iterator first);
  Log m_log;
  Result m_base;
  Key m_cut{};
};
} // namespace OASIS::TRAIN
