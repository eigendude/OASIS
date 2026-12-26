/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "cones.hpp"
#include "train/rails.hpp"

namespace OASIS::CONES
{
// Draw with the destination eye, including the virtual Hallway orbit.
void Draw(cv::Mat& image,
          const cv::Affine3d& fromT0,
          const TRAIN::Lens& lens,
          std::span<const Fix> fixes);
// Compact plan for Station's close-up, whose field excludes most cones
void Plan(cv::Mat& image, const TRAIN::Scene& scene, std::span<const Fix> fixes);
} // namespace OASIS::CONES
