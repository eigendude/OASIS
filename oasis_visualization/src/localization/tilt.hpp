/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera.hpp"

#include <array>
#include <cstdint>
#include <string_view>

namespace OASIS::LOCALIZATION
{
// Optical +Z depression below horizontal, positive down
struct Tilt
{
  double radians; // [-pi/2, pi/2] for a nonvertical optical axis
  double variance; // Marginal variance in rad², including systematic errors
};

// Numerical evidence from one hypothesis, including unsuccessful fits
struct TagTrial
{
  TagTrial(std::string_view name, int a = -1, int b = -1) : method(name), first(a), second(b) {}
  std::string_view method; // IPPE, joint, omission or consensus
  int first = -1; // Input print index, omitted for omission, -1 for all
  int second = -1; // Pair partner or IPPE branch, -1 if unused
  std::string_view result = "started"; // Final solver gate or success
  double reciprocal = NAN; // SVD reciprocal condition of information (m, rad)
  double peak = NAN; // Maximum detector corner error, px
  double score = NAN; // Penalized squared IPPE residual, dimensionless
  std::vector<std::array<double, 4>> errors; // Trial corner norms by print, px
};

// Solutions and residuals stay in the input print order. Retain both planar
// modes on a tie, even when there is no publishable camera pose.
struct TagReport
{
  std::vector<std::vector<Estimate>> modes; // IPPE candidates in T0
  std::vector<std::array<double, 4>> corners; // Corner errors in detector order, px
  std::vector<double> peak; // Largest corner residual per print, px
  std::vector<double> omitted; // Prediction when withheld, px, NaN if unavailable
  double separation = NAN; // Best pair disagreement, squared Mahalanobis units
  std::vector<TagTrial> trials; // In evaluation order, including rejected modes
  std::string_view result = "unattempted"; // Terminal gate or accepted fit
  int invalid = -1; // Input print index at a validation failure, else -1
  bool ambiguous = false; // Multiple incompatible fits remain plausible
};

// Fresh visual measurement only. Geometry and gravity rank the alternatives.
// The lens columns are shared one-sigma perturbations of fx, fy, cx, cy in px.
std::optional<Estimate> RegisterTags(const std::vector<Print>& prints,
                                     const cv::Matx33d& k,
                                     double tolerance,
                                     TagReport& report,
                                     std::optional<Tilt> gravity = {},
                                     const Estimate* previous = nullptr,
                                     const cv::Matx44d& lens = cv::Matx44d::eye() * .5,
                                     const std::vector<cv::Vec4d>& boundaries = {});

// Static hold with finite motion uncertainty. A new map resets the instance.
class CameraMount
{
public:
  std::optional<Estimate> Observe(const std::vector<Print>& prints,
                                  const cv::Matx33d& k,
                                  double tolerance,
                                  std::optional<Tilt> gravity,
                                  int64_t stamp = 0,
                                  bool movable = false,
                                  const std::vector<cv::Vec4d>& boundaries = {});
  std::optional<Estimate> Predict(int64_t stamp, bool movable, std::optional<Tilt> gravity) const;
  int64_t LastFix() const { return m_stamp; }
  const TagReport& Report() const { return m_report; }

private:
  std::optional<Estimate> m_reference;
  int64_t m_stamp = 0;
  cv::Matx33d m_k{};
  TagReport m_report;
};
using FalconMount = CameraMount;

// Project a T0 camera pose and its fixed-axis covariance onto depression
std::optional<Tilt> CameraTilt(const Estimate& camera);

// A fixed camera uses only the direction of stationary specific force.
// Keep the time of the actual measurement, including on delayed video.
class TiltHistory
{
public:
  struct Sample
  {
    int64_t ns; // Source time in ns on the exposure clock
    Tilt angle; // Inclination after the fixed optical mount correction
  };

  // Optical axes (right, down, forward), m/s² and (m/s²)². An invalid
  // observation interrupts support until a subsequent good sample.
  void Add(int64_t ns, const cv::Vec3d& up, const cv::Matx33d& covariance, Tilt mount = {});
  std::optional<Sample> At(int64_t exposureNs) const;

private:
  std::deque<Sample> m_samples;
};

// Condition a single visual fit on one independent gravity observation.
// Preserve the visual estimate if the update conflicts with its inliers.
bool FuseTilt(Estimate& camera,
              Tilt gravity,
              const std::vector<Print>& prints,
              const cv::Matx33d& k,
              double tolerance);
} // namespace OASIS::LOCALIZATION
