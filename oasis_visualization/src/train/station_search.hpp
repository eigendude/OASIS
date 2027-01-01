/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "localization/camera.hpp"
#include "station_shadow.hpp"
#include "vision.hpp"

namespace OASIS::TRAIN
{
// Separate heavy worker, one per immutable survey. No access to the
// preview, selected rivals, prior train state, or renderer. The caller
// supplies the measured mount and CameraInfo joined to this exact frame.
class StationSearch
{
public:
  StationSearch(const Scene& scene, const cv::Mat& side);
  // Returns raw Station peaks even if physical association is withheld.
  // An empty search alone cannot establish a visible miss.
  std::optional<OpticalEvent> Measure(int64_t ns,
                                      const LOCALIZATION::StationSupport& provenance,
                                      const LOCALIZATION::Estimate& mount,
                                      const cv::Matx33d& k,
                                      const cv::Vec<double, 5>& distortion,
                                      const cv::Mat& bgr);

private:
  const Scene& m_scene;
  Vision m_search;
};
} // namespace OASIS::TRAIN
