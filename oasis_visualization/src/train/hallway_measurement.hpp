/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "metric.hpp"

namespace OASIS::TRAIN
{
// One diagnostic from the installed camera estimator, at the RGB stamp
struct HallwayFix
{
  int64_t ns{}, support{}; // ROS ns, independent support never renewed by holds
  uint64_t callback{}; // Registration callback ordinal, detects gaps
  int64_t previous{}; // Preceding RGB stamp according to producer, ns
  int state{}; // LOCALIZATION::Registration ordinal
  bool predicted{}; // Published on the prediction path only
  std::string outcome; // RegistrationTrace result, including negative evidence
  std::vector<int> accepted; // Supporting print indices
  int64_t entry{}, finished{}; // Producer callback timestamps, ROS ns
};

// The frozen field has no hardware lifetime ID. Bind one loaded instance
// to a continuous registration epoch and compatible measured pose.
class HallwayBackground
{
public:
  void Observe(const HallwayFix& fix);
  void Invalidate();
  bool Admit(int64_t pose);
  int64_t Bound() const { return m_bound; }

private:
  int64_t m_bound{}, m_last{}, m_first{};
  uint64_t m_callback{};
  bool m_invalid{};
};

// A provisional decision must be replaced or withdrawn on its original key
enum class HallwayJoin
{
  Wait, // More metadata may arrive
  Reject, // Explicit negative evidence, expiry or discontinuity
  Preview, // Conditional geometry, never an independent observation
  Final // Complete exact or causal depth join
};

// The first later trace closes a depth interval, never supplies its pose
HallwayJoin JoinHallway(int64_t ns, bool depth, const HallwayFix& prior, const HallwayFix* next);

// Mutually exclusive hypotheses from one sensor, no tracker feedback
struct HallwaySample
{
  OpticalEvent event; // Production peaks and full-resolution veto strip
  bool changed{}; // Frozen background compatible with this lens
  std::array<Vision::Probes, 2> stripes; // Original pixels of retained color modes
  DepthPair hybrid; // Per-mode changed-surface diagnostics
  std::array<Peak, 2> volume{}; // Independent current-pose occupancy modes
  int count{}; // Number of volume modes
  std::string reason; // Detection or abstention reason
};

// One worker owns each instance. The caller retains the pixels until return.
class HallwayDetector
{
public:
  explicit HallwayDetector(const Scene& scene, std::unique_ptr<MetricSurvey> survey = {});
  HallwaySample Measure(
      int64_t ns, const Lens& lens, const cv::Mat& pixels, bool depth, bool epochValid = true);

private:
  Vision m_vision;
  std::unique_ptr<MetricSurvey> m_survey;
};
} // namespace OASIS::TRAIN
