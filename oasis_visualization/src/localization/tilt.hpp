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

// New poses need distinct sheets. One sheet may return a compatible
// previous estimate with increased uncertainty, never a new pose.
// The lens columns are shared one-sigma perturbations of fx, fy, cx, cy in px.
std::optional<Estimate> RegisterTags(const std::vector<Print>& prints,
                                     const cv::Matx33d& k,
                                     double tolerance,
                                     TagReport& report,
                                     std::optional<Tilt> gravity = {},
                                     const Estimate* previous = nullptr,
                                     const cv::Matx44d& lens = cv::Matx44d::eye() * .5,
                                     const std::vector<cv::Vec4d>& boundaries = {});

// Visual support for a stamped update. Prediction is queried separately.
enum class Registration
{
  Unavailable, // No accepted current observation
  Observed, // Fresh absolute solve, including acquisition
  Filtered, // Current observations and stationary corner history
  Confirmed, // Current quad supports only an unexpired prior
  Moving // Fresh solve after a coherent displacement
};

// One instance per camera and calibration revision. Timestamps are integer
// exposure ns. Zero selects independent, untimed compatibility mode.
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
  Registration State() const { return m_state; }
  int64_t LastFix() const { return m_stamp; }
  double InnovationPixels() const { return m_innovation; }
  size_t Inliers() const { return m_inliers.size(); }
  const std::vector<size_t>& Accepted() const { return m_inliers; }
  const TagReport& Report() const { return m_report; }

private:
  struct Track
  {
    Print mean; // One factor per landmark, in the original calibrated grid
    cv::Point2d residual; // Last centroid offset from the running mean, px
    int64_t stamp; // Most recent inlier exposure, ns
    int samples; // Saturating effective length of the running mean
  };

  std::vector<Track> m_tracks;
  Registration m_state = Registration::Unavailable;
  Cov m_axisError{};
  std::optional<double> m_height;
  bool m_moving = false;
  int64_t m_last = 0;
  double m_innovation = 0.;
  std::vector<size_t> m_inliers;
  std::optional<Estimate> m_reference;
  int64_t m_stamp = 0;
  cv::Matx33d m_k{};
  TagReport m_report;
};
using FalconMount = CameraMount;

// Validated inclination from optical specific force (m/s²) and its covariance
std::optional<Tilt> Inclination(const cv::Vec3d& up, const cv::Matx33d& covariance);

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
