/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <deque>
#include <optional>
#include <span>
#include <vector>

#include <opencv2/core/affine.hpp>

namespace OASIS::LOCALIZATION
{
using Cov = cv::Matx<double, 6, 6>;
using Vector = cv::Vec<double, 6>;

// Rotate the translation and fixed-axis rotation blocks together
inline Cov Axes(const cv::Matx33d& rotation)
{
  Cov out = Cov::zeros();
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      out(i, j) = out(i + 3, j + 3) = rotation(i, j);
  return out;
}

// Centre and fixed-axis orientation in T0. Covariance follows ROS ordering.
struct Estimate
{
  cv::Affine3d pose; // T0 from object, metres
  Cov covariance{}; // Total XYZ, rotation XYZ, metres and radians
  // Columns of a shared square root, included in covariance. Matching
  // columns across estimates refer to the same survey perturbation.
  std::vector<Vector> shared{};
};

// Outer product of the separation in T0 tangent axes (metres and radians)
Cov Displacement(const Estimate& from, const Estimate& to);

// Transfer shared uncertainty from a reference origin to a point at offset m
Cov Transport(const Cov& covariance, cv::Vec3d offset);

// One identified print in a single exposure, including independent map error
struct Print
{
  // Independent landmark error plus optional shared survey modes. Each
  // mode is already transported to the print centre. All prints use the
  // same column order. A print with no shared contribution may omit it.
  Estimate landmark; // T0 centre and covariance excluding shared origin error
  std::vector<cv::Point3d> xyz; // Surveyed corners in T0, metres
  std::vector<cv::Point2d> uv; // Corresponding pixel centres, OpenCV convention
};

// Resolve mapped AprilTags from a rectified HD exposure
std::optional<Estimate> Tags(const std::vector<Print>& prints,
                             const cv::Matx33d& k,
                             double tolerance);

// Compatibility entry point for rectified Desk detections
std::optional<Estimate> DeskTags(const std::vector<Print>& prints,
                                 const cv::Matx33d& k,
                                 double tolerance);

// One accepted Station exposure
struct StationFit
{
  Estimate camera; // Optical pose in T0 from this exposure alone
  Print support; // Actual inlier pixels paired with mapped corners
  bool full; // True only when the complete detection passes without recovery
};

// Hold a fixed mount while the visible corners agree with its projection
class StationMount
{
public:
  // Start a new instance on a map revision
  Estimate Update(const StationFit& fit, const cv::Matx33d& k, const cv::Mat& distortion);
  // A gap breaks a run of small shifts without moving the reference
  void Interrupt() { m_steps = 0; }
  bool Changing() const { return m_steps > 0; }

private:
  std::optional<Estimate> m_reference;
  bool m_full = false;
  Print m_pixels;
  cv::Mat m_change; // Short-lived transfer of fixed print pixels
  int m_steps{};
};

// Full 8 by 6 detection, row-major in either OpenCV orientation. The
// surveyed board supplies T0 coordinates, never a camera position prior.
// Optional matching raw BGR pixels permit remeasuring up to two rejected
// corners. Recovered support is always partial for mount selection.
std::optional<StationFit> StationGrid(std::span<const cv::Point2f> corners,
                                      const cv::Matx33d& k,
                                      const cv::Mat& distortion,
                                      const Estimate& board,
                                      const cv::Mat& bgr = {});

// Register visible corners near a predicted optical-from-board transform.
// Board consensus isolates robust inlier selection from map placement.
std::optional<StationFit> Station(const cv::Mat& gray,
                                  const cv::Matx33d& k,
                                  const cv::Mat& distortion,
                                  const Estimate& board,
                                  const cv::Affine3d& opticalFromBoard,
                                  bool boardConsensus = false);

// Optional compact evidence from the existing 24 native refinements.
// Slots are canonical row-major IDs 0..23 of the 8 by 6 print.
struct StationCorner
{
  cv::Point2f pixel; // Distorted pixel centre, full native frame
  int16_t contrast{}; // Signed diagonal difference in 8-bit levels
  bool visible{}; // Actual refinement available on this exposure
};

// Independent, still-applicable identified print required. This cannot
// bootstrap a new mount or establish that the rail did not move.
std::optional<StationFit> StationFeatures(std::span<const StationCorner> corners,
                                          const cv::Matx33d& k,
                                          const cv::Mat& distortion,
                                          const Estimate& board,
                                          const cv::Affine3d& opticalFromBoard,
                                          std::span<const double> reliefM = {});

// Initialize from the inner lattice when an outer square is hidden.
// Only independently refined and phase-checked pixels support this fit.
// It is always partial, even if the seed has all 48 intersections.
std::optional<StationFit> StationInnerGrid(const cv::Mat& gray,
                                           const cv::Matx33d& k,
                                           const cv::Mat& distortion,
                                           const Estimate& board);

// Acquire a shifted Station mount when the boxcar hides the lower rows.
// With board consensus, try five rows before four.
// The complete width and white top margin establish absolute indices.
std::optional<StationFit> StationUpperGrid(const cv::Mat& gray,
                                           const cv::Matx33d& k,
                                           const cv::Mat& distortion,
                                           const Estimate& board,
                                           bool boardConsensus = false);

// Least-squares slope over recent exposures, expressed in T0
struct Motion
{
  Vector rate{}; // Linear m/s then angular rad/s, XYZ
  Cov covariance{}; // SI slope covariance, including shared modes
};

class Velocity
{
public:
  // Source time in nanoseconds. Reset on a map revision or an observation gap.
  std::optional<Motion> Update(int64_t stamp, const Estimate& sample);

private:
  std::deque<std::pair<int64_t, Estimate>> m_history;
};
} // namespace OASIS::LOCALIZATION
