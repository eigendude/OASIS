/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "station_search.hpp"

#include "registration.hpp"

#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
StationSearch::StationSearch(const Scene& scene, const cv::Mat& side)
  : m_scene(scene), m_search(scene, side.clone())
{
  if (side.type() != CV_8UC1 || side.size() != cv::Size(52, 26))
    throw std::invalid_argument("Missing Station side panel");
}

std::optional<OpticalEvent> StationSearch::Measure(int64_t ns,
                                                   const LOCALIZATION::StationSupport& provenance,
                                                   const LOCALIZATION::Estimate& mount,
                                                   const cv::Matx33d& k,
                                                   const cv::Vec<double, 5>& distortion,
                                                   const cv::Mat& bgr)
{
  // Match the native 640 by 480 grid and OpticalInput's absolute
  // CameraInfo tolerances in pixels and distortion coefficients
  if (StationAt(provenance, ns) != LOCALIZATION::StationPose::Measured || bgr.type() != CV_8UC3 ||
      bgr.size() != cv::Size(640, 480) || !(cv::norm(k - m_scene.stationK) <= .1) ||
      !(cv::norm(cv::Mat(distortion).reshape(1, 1), m_scene.stationD) <= .0001) ||
      !cv::checkRange(mount.pose.matrix) || !ValidCovariance(mount.covariance))
    return {};
  cv::Mat gray;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  OpticalEvent e;
  e.ns = ns;
  e.source = 1;
  m_search.Measure(e, {mount.pose.inv(), k, distortion, mount.covariance}, gray);
  return e;
}
} // namespace OASIS::TRAIN
