/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "cones/cones.hpp"

#include <functional>
#include <memory>

#include <rclcpp/node.hpp>

namespace oasis_visualization
{
// One native HD stream with an exact exposure join and one pending job.
// The sink runs on the camera worker. The image is borrowed for this call.
class ConeCamera
{
public:
  // The exposures are the conventional and independent neural inputs.
  using Sink = std::function<void(const cv::Mat&,
                                  const OASIS::CONES::Exposure&,
                                  const OASIS::CONES::Exposure&,
                                  std::span<const cv::Affine3d>,
                                  std::chrono::steady_clock::time_point)>;
  ConeCamera(rclcpp::Node& node, const std::string& name, const cv::Matx33d& k, Sink sink);
  ~ConeCamera();
  void SetDesks(const std::array<cv::Affine3d, 3>& desks);

private:
  struct Impl;
  std::unique_ptr<Impl> m_impl;
};
} // namespace oasis_visualization
