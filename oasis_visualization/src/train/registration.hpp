/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "scene.hpp"

#include <array>
#include <cstddef>
#include <optional>

namespace OASIS::TRAIN
{
using Quad = std::array<cv::Point2d, 4>;
// Rectified pixel centers indexed by decoded ID, in detector corner order
using Corners = std::array<std::optional<Quad>, 10>;

// J1_base pose covariance in metres and radians with positive marginal variances
bool ValidCovariance(const cv::Matx<double, 6, 6>& covariance);

// Evidence for an existing Falcon transform in one detector result
enum class ProjectionSupport
{
  Conflict, // The prints contradict the projection
  Partial, // No conflict, but insufficient baseline to refresh the pose
  Verified // Two widely spaced prints agree with the projection
};

// Evidence for the retained transform, without changing the measured pixels
struct FalconCheck
{
  ProjectionSupport support; // Whether to cancel, retain or renew the fix
  std::optional<std::size_t> outlier{}; // Excluded room print ID, if any
};

FalconCheck CheckFalcon(const Scene& scene, const Corners& observations, const cv::Affine3d& pose);

// Verify an established optical-from-J1_base pose without solving for motion
bool ConfirmsHallway(const Scene& scene, const Corners& observations, const cv::Affine3d& pose);

// Recover optical-from-J1_base (metres) using the surveyed room prints.
// The previous pose is only used to suppress subpixel jitter after a fit.
std::optional<cv::Affine3d> RegisterHallway(const Scene& scene,
                                            const Corners& observations,
                                            const std::optional<cv::Affine3d>& previous);
} // namespace OASIS::TRAIN
