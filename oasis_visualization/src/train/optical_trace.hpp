/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "vision.hpp"

#include <iomanip>
#include <sstream>

namespace OASIS::TRAIN
{
// Version three uses T0 and ROS ns throughout. Decimal doubles round-trip exactly.
inline void TraceState(std::ostream& out, const std::optional<State>& state)
{
  if (!state)
  {
    out << " 0";
    return;
  }
  const auto& x = *state;
  out << ' ' << x.observedNs << ' ' << int(x.views) << ' ' << x.mean[0] << ' ' << x.mean[1];
  for (double v : x.cov.val)
    out << ' ' << v;
}

// The mask reports projection of each surveyed body center onto the
// sensor. Occlusion, support and identity are independent tests.
inline std::string TraceLens(const Scene& scene,
                             const OpticalEvent& e,
                             int64_t pose,
                             const Lens& lens)
{
  std::ostringstream out;
  out << std::setprecision(17) << "lens " << e.ns << ' ' << int(e.source) << ' ' << pose << ' ';
  const int width = e.source == 1 ? 640 : e.source == 8 ? 960 : 1920;
  const int height = e.source == 1 ? 480 : e.source == 8 ? 540 : 1080;
  for (int i = 0; i + 1 < scene.JointCount(); ++i)
  {
    // Body midpoint in the rear-axle frame, in metres
    auto center = scene.Pose(scene.Distance(i)) * cv::Vec3d(.079, 0, .08);
    auto p = lens.Pixel(center);
    out << ((lens.optical * center)[2] > 0 && p.x >= 0 && p.y >= 0 && p.x < width && p.y < height
                ? '1'
                : '0');
  }
  out << ' ' << lens.fisheye;
  for (double v : lens.k.val)
    out << ' ' << v;
  for (double v : lens.d.val)
    out << ' ' << v;
  for (double v : lens.optical.matrix.val)
    out << ' ' << v;
  for (double v : lens.covariance.val)
    out << ' ' << v;
  out << " T0";
  return out.str();
}

inline std::string TraceEvent(const OpticalEvent& e,
                              const char* outcome,
                              int64_t rewind,
                              const OpticalHistory::Result* result)
{
  std::ostringstream out;
  out << std::setprecision(17) << "event " << e.ns << ' ' << int(e.source) << ' ' << e.receipt
      << ' ' << e.decoded << ' ' << e.ready << ' ' << e.done << ' ' << e.backlog << ' ' << e.count;
  for (const auto& p : e.peaks)
    out << ' ' << p.s << ' ' << p.scale << ' ' << p.score << ' ' << p.shared << ' ' << p.support;
  out << ' ' << e.from << ' ' << e.speed << ' ' << e.speedScale << ' ' << e.support << ' '
      << outcome << ' ' << rewind;
  if (result)
  {
    const auto& r = *result;
    out << ' ' << r.reason << ' ' << r.selected << ' ' << r.residual << ' ' << r.variance << ' '
        << r.occupancy << ' ' << r.depthNs << ' ' << r.adjustment << ' ' << r.sensitivity << ' '
        << r.shared << ' ' << r.winding << ' ' << (r.pending ? r.pending->ns : 0);
    TraceState(out, r.state);
  }
  // Lossless run lengths preserve the complete range veto input on rewind
  out << " strip " << (e.corridor ? e.corridor->size() : 0);
  if (e.corridor)
  {
    const auto& cells = *e.corridor;
    for (size_t i = 0; i < cells.size();)
    {
      const auto& a = cells[i];
      size_t j = i + 1;
      while (j < cells.size() && cells[j].match == a.match && cells[j].blocked == a.blocked &&
             cells[j].coverage == a.coverage)
        ++j;
      out << ' ' << j - i << ' ' << a.match << ' ' << a.blocked << ' ' << a.coverage;
      i = j;
    }
  }
  return out.str();
}
} // namespace OASIS::TRAIN
