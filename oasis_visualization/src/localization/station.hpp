/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera.hpp"
#include "train/rails.hpp"

#include <cstdint>
#include <string_view>

namespace OASIS::LOCALIZATION
{
// Check the measured mount on a raw exposure skipped by the detector.
// The optical transform maps T0 into the camera, with translations in m.
// Used only for the inset. No measured or predicted state is updated.
bool VerifyStationProjection(const TRAIN::Scene& scene,
                             const cv::Mat& bgr,
                             const cv::Affine3d& boardInT0,
                             const cv::Affine3d& optical);

// One stationary interval on a single map and calibrated camera.
// Every measured output requires independent board support on this exposure.
class StationCalibration
{
public:
  explicit StationCalibration(const TRAIN::Scene& scene);

  // ROS exposure time in ns, raw BGR at the surveyed lens. Missing fits
  // can only yield a short display prediction, never a measurement.
  std::optional<Estimate> Update(int64_t ns,
                                 const cv::Mat& bgr,
                                 const std::optional<StationFit>& fit);
  // Current distributed ridge support, zero through two
  int RailCount() const { return m_visible.Count(); }
  // Fresh support before updating the projection, including disagreement
  const TRAIN::Rails::Lines& Visible() const { return m_visible; }
  // Normal agreement only, evaluated across both actual support spans
  std::string_view RailStatus() const;
  // Last independent validation of a multi-exposure board fit, ns
  int64_t Refined() const { return m_refined; }
  // Check this full exposure independently of past validation.
  bool Confirmed(int64_t ns, const StationFit& fit) const;
  // Best sustained rail support this interval, -1 before convergence
  int Quality() const { return m_quality; }
  // Last independent board exposure in ns, zero without a reference
  int64_t Observed() const { return m_observed; }
  // Local to this calibration generation, increments on reacquisition
  uint64_t Revision() const { return m_revision; }
  bool Changing() const { return m_mount.Changing(); }
  // Negative evidence breaks consecutive support and prediction leases
  void Interrupt();

private:
  using Lines = TRAIN::Rails::Lines;
  TRAIN::Rails m_rails;
  TRAIN::Lens m_lens;
  StationMount m_mount;
  std::optional<Estimate> m_anchor, m_aligned;
  std::optional<cv::Affine3d> m_candidate;
  int m_streak{};
  uint64_t m_revision{};
  Estimate m_lastMeasurement;
  Lines m_lines, m_visible;
  int64_t m_last{}, m_observed{}, m_refined{};
  int m_quality{-1};
  std::vector<Print> m_window;
};
} // namespace OASIS::LOCALIZATION
