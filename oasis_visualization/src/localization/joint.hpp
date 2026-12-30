/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "exposure.hpp"

namespace OASIS::LOCALIZATION
{
// A surveyed tag in the same raw optical grid as the checkerboard.
// Use canonical map slots and count even rejected detections.
struct TagSample
{
  size_t slot;
  bool trusted; // Initialized fixed reference outside excluded screens
  Print print;
};

// Joint *measurement* only. Each independent source must be observable
// and predict the other source within the Station registration limit.
// Calibration changes start a new generation. Use a single survey basis.
std::optional<Estimate> JointCamera(const ExposureEstimate& grid,
                                    const StationFit& board,
                                    const ExposureEstimate& batch,
                                    std::span<const TagSample> tags,
                                    const cv::Matx33d& k,
                                    const cv::Mat& distortion);
} // namespace OASIS::LOCALIZATION
