/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "bridges.hpp"
#include "depth_mesh.hpp"
#include "hallway_tags.hpp"
#include "kinect.hpp"
#include "pose/pose_overlay.hpp"
#include "tv.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <vector>

namespace OASIS::TRAIN
{
// A single revolution of the rectified optical camera around J1's vertical.
// Keep the path fixed while reprojecting the latest finished HUD each frame.
class HallwayOrbit
{
public:
  // Seconds per turn, including acceleration and braking
  static constexpr double DURATION = 16.;

  HallwayOrbit(const cv::Affine3d& fromJ1,
               std::span<const cv::Affine3d, 3> desks,
               const Lens& lens);

  // Optical from J1 at elapsed seconds. Both endpoints are exactly home.
  cv::Affine3d View(double elapsed) const;

  // Widen the field to frame the outer desks, easing back to the real lens
  Lens LensAt(double elapsed) const;

  // Keep the launch registration available across missing scene replies
  const cv::Affine3d& Home() const { return m_home; }
  std::span<const cv::Affine3d, 3> Desks() const { return m_desks; }

  // Reproject this exposure in place. The source camera may have a newer
  // registration than the one used to start the orbit.
  void Render(cv::Mat& image,
              const cv::Mat& depthMm,
              const HudDepth& paint,
              const cv::Affine3d& fromJ1,
              double elapsed,
              const cv::Affine3d& boardInJ1,
              std::span<const POSE::Person> people = {},
              const Display& display = {},
              std::span<const TagCorners> tags = {},
              const Bridges* bridges = nullptr,
              const Kinect* kinect = nullptr);

private:
  cv::Affine3d m_home;
  Lens m_lens;
  std::array<cv::Affine3d, 3> m_desks;
  cv::Vec3d m_center{};
  // Inverse depth, boxcar flag and BGR for each destination pixel
  std::vector<uint64_t> m_nearest;
};

// Repeat while the HUD is open. A manual turn uses the same clock.
class OrbitPlayback
{
public:
  using Time = std::chrono::steady_clock::time_point;

  void SetHudOpen(bool open);
  bool Running() const { return m_start.has_value(); }
  void Start(Time now);

  // Elapsed seconds for this frame, or no value for live camera pixels
  std::optional<double> Update(Time now, bool registered);

private:
  bool m_open{};
  Time m_resume{Time::min()};
  std::optional<Time> m_start;
};
} // namespace OASIS::TRAIN
