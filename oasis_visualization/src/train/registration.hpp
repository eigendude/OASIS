/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "localization/tilt.hpp"
#include "scene.hpp"

#include <array>
#include <cstddef>
#include <optional>

namespace OASIS::TRAIN
{
using Quad = std::array<cv::Point2d, 4>;
// Rectified pixel centers in scene print order, in detector corner order
using Corners = std::vector<std::optional<Quad>>;

// T0 pose covariance in metres and radians with positive marginal variances
bool ValidCovariance(const cv::Matx<double, 6, 6>& covariance);

// Evidence for an existing Falcon transform in one detector result
enum class ProjectionSupport
{
  Conflict, // The prints contradict the projection
  Partial, // No conflict, but unresolved geometry to refresh the pose
  Verified // The observation independently resolves the projection
};

// Evidence for the retained transform, without changing the measured pixels
struct FalconCheck
{
  ProjectionSupport support; // Whether to cancel, retain or renew the fix
  std::optional<std::size_t> outlier{}; // Excluded room print slot, if any
};

FalconCheck CheckFalcon(const Scene& scene, const Corners& observations, const cv::Affine3d& pose);

// Verify an established optical-from-T0 pose without solving for motion
bool ConfirmsHallway(const Scene& scene, const Corners& observations, const cv::Affine3d& pose);

// Optional provenance for the current Hallway exposure. Indices in the
// mount's TagReport refer to slots here, independent of detector order.
struct HallwayFit
{
  std::string_view stage = "input"; // Last stage entered, including early exits
  std::vector<size_t> slots; // Survey indices admitted to the solver
  std::vector<std::array<double, 4>> prior; // Errors against leased prior, px
  LOCALIZATION::TagReport independent; // Unfiltered trials when no mount is supplied
  double gate = NAN; // Maximum admissible inlier corner norm, px
};

// Recover optical-from-T0 (metres) using the surveyed room prints.
// The previous pose is only used to suppress subpixel jitter after a fit.
std::optional<cv::Affine3d> RegisterHallway(const Scene& scene,
                                            const Corners& observations,
                                            const std::optional<cv::Affine3d>& previous,
                                            LOCALIZATION::Estimate* posterior = nullptr,
                                            LOCALIZATION::CameraMount* mount = nullptr,
                                            int64_t stamp = 0,
                                            HallwayFit* trace = nullptr);
} // namespace OASIS::TRAIN
