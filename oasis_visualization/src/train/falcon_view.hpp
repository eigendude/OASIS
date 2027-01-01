/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "localization/exposure.hpp"
#include "registration.hpp"
#include "stationary_interval.hpp"

namespace OASIS::TRAIN
{
// Only an independently registered pair can start a stationary interval.
// Test all current fixed ink, even on frames with no independent solution.
class FalconView
{
public:
  using Camera = LOCALIZATION::Estimate;
  struct Sample
  {
    Camera camera; // T0 from the optical frame, metres and radians
    int64_t source; // Last independent visual observation, ROS ns
    int64_t inertial; // Latest causal stationary decision, ROS ns
  };

  std::optional<Sample> Observe(const Scene& scene,
                                int64_t ns,
                                const Corners& corners,
                                const std::optional<Camera>& measured,
                                const std::optional<StationaryInterval::Window>& rest)
  {
    if (measured)
    {
      m_anchor.reset();
      if (rest &&
          CheckFalcon(scene, corners, measured->pose.inv()).support == ProjectionSupport::Verified)
        m_anchor = Sample{*measured, ns, rest->last.count()};
      return Sample{*measured, ns, 0};
    }
    if (!m_anchor || !rest || rest->since.count() > m_anchor->source ||
        rest->exposure.count() != ns || ns <= m_anchor->source ||
        CheckFalcon(scene, corners, m_anchor->camera.pose.inv()).support ==
            ProjectionSupport::Conflict)
    {
      m_anchor.reset();
      return {};
    }
    auto held = *m_anchor;
    held.inertial = rest->last.count();
    LOCALIZATION::ExposureHistory::Expand(held.camera, ns - held.source, false);
    return held;
  }

private:
  std::optional<Sample> m_anchor;
};
} // namespace OASIS::TRAIN
