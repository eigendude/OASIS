/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera.hpp"

namespace OASIS::LOCALIZATION
{
// Conservative image envelope, before clipping to the detector grid
struct Region
{
  cv::Rect bounds; // Pixel-centre indices covering the projected corners
  double sigma; // Largest directional linearized scale, px
  double growth; // Motion allowance in px/s since visual support
};

std::optional<Region> ProjectRegion(const Estimate& camera,
                                    const Print& print,
                                    const cv::Matx33d& k,
                                    const std::vector<double>& distortion,
                                    bool movable);
} // namespace OASIS::LOCALIZATION
