/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "bridges.hpp"
#include "camera_layer.hpp"
#include "depth_mesh.hpp"
#include "hallway_gpu.hpp"
#include "hallway_tags.hpp"
#include "orbit_playback.hpp"
#include "pose/pose_overlay.hpp"
#include "tv.hpp"
#include "tv_cabinet.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace OASIS::TRAIN
{
// Display-only state delivered with the pixels, never localization input
struct OrbitPrints
{
  cv::Affine3d sourceFromT0; // Actual RGB view, including launch fallback
  double seconds; // Elapsed turn time in (0, DURATION)
  bool metric; // Registered depth matched the preview exposure
  HallwayTags prints; // Resolved T0 corners in metres before occlusion
};

// Exact projection used for a rendered frame, including virtual zoom
struct HudView
{
  cv::Affine3d fromT0;
  Lens lens;
  std::optional<OrbitPrints> orbit{}; // Present only after an orbit draw
};

// A single revolution of the rectified optical camera around T0's vertical.
// Keep the path fixed while reprojecting the latest finished HUD each frame.
class HallwayOrbit
{
public:
  // Seconds per turn, including acceleration and braking
  static constexpr double DURATION = OrbitPlayback::DURATION;

  HallwayOrbit(const cv::Affine3d& fromT0,
               std::span<const cv::Affine3d, 3> desks,
               const Lens& lens,
               std::shared_ptr<HallwayGpu> gpu = {});

  // Optical from T0 at elapsed seconds. Both endpoints are exactly home.
  cv::Affine3d View(double elapsed, const std::optional<OrbitFocus>& focus = {}) const;

  // Widen the field to frame the outer desks, easing back to the real lens
  Lens LensAt(double elapsed) const;

  // Keep the launch registration available across missing scene replies
  const cv::Affine3d& Home() const { return m_home; }
  std::span<const cv::Affine3d, 3> Desks() const { return m_desks; }

  // Reproject this exposure in place. The source camera may have a newer
  // registration than the one used to start the orbit.
  HudView Render(cv::Mat& image,
                 const cv::Mat& depthMm,
                 const HudDepth& paint,
                 const cv::Affine3d& fromT0,
                 double elapsed,
                 const cv::Affine3d& boardInT0,
                 std::span<const POSE::Person> people = {},
                 const Display& display = {},
                 std::span<const TagCorners> tags = {},
                 const Bridges* bridges = nullptr,
                 const std::optional<OrbitFocus>& focus = {},
                 const CameraLayer* cameras = nullptr,
                 const TvCabinet* cabinet = nullptr);

private:
  void ProjectCpu(const cv::Mat& image,
                  const cv::Mat& depthMm,
                  const HudDepth& paint,
                  const OrbitProjection& projection);
  std::shared_ptr<HallwayGpu> m_gpu;
  cv::Affine3d m_home;
  Lens m_lens;
  std::array<cv::Affine3d, 3> m_desks;
  cv::Vec3d m_center{};
  // Inverse depth, boxcar flag and BGR for each destination pixel
  std::vector<uint64_t> m_nearest;
};
} // namespace OASIS::TRAIN
