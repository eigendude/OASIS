/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "optical.hpp"

namespace OASIS::TRAIN
{
// One accepted posterior and its conditional Rauch–Tung–Striebel result.
// The caller owns the sequence. Never feed these estimates into Insert.
struct OpticalKnot
{
  int64_t ns{}; // Evaluation time in source ns, may be between exposures
  int64_t segment{}; // First accepted exposure after initialization or relocation
  State filtered; // Unwrapped posterior before backward recursion
  State smoothed; // Conditional result, retains the preceding observation stamp
  double shared{}; // Forward registration allowance in metres
  double envelope{}; // Largest forward allowance in the smoothing interval
  int64_t through{}; // Latest contributing exposure in this segment, ns
  cv::Matx22d gain{}; // J_i, multiply by next smoothed covariance for lag-one cross covariance
  std::optional<cv::Matx22d> nextCross{}; // Rows k+1, columns k, same evidence horizon
  uint8_t source{}; // One accepted exposure or zero at an intermediate query
  uint8_t sources{}; // Union of contributing camera bits on the interval
};

// Conditional optical smoothing. Caller supplies only messages delivered
// by the requested deadline. A new query sees all rewound checkpoints.
class OpticalSmoother
{
public:
  // For an offline archive, append the final result at each accepted
  // exposure in chronological order, then run one backward pass.
  static OpticalKnot Knot(const OpticalHistory::Result& result, uint8_t source = 0);
  static void Smooth(std::span<OpticalKnot> ordered, const OpticalMotion& motion = OpticalBaseline);

  // Start at this exact accepted event. Return only same-segment
  // corrections conditioned together on the supplied history snapshot.
  static std::vector<OpticalKnot> Corrections(const OpticalHistory& history,
                                              int64_t ns,
                                              uint8_t source,
                                              int64_t throughNs);

  // Query the retained window, including observations at throughNs.
  // No support if the preceding checkpoint expired or identity was lost.
  static std::optional<OpticalKnot> At(const OpticalHistory& history,
                                       int64_t ns,
                                       int64_t throughNs,
                                       const char** reason = nullptr);
};
} // namespace OASIS::TRAIN
