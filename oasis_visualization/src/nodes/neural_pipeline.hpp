/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "cone_camera.hpp"

namespace oasis_visualization
{
// Shares the conventional detector's sampled, rectified image. Only the
// Desk instance owns the fusion timer and subscribes to remote evidence.
class NeuralPipeline
{
public:
  NeuralPipeline(rclcpp::Node& node,
                 const std::string& id,
                 const std::string& survey,
                 const std::string& statePath,
                 const std::string& encoder = {},
                 const std::string& head = {},
                 const std::string& revision = "native-hd-v1");
  ~NeuralPipeline();
  void SetDesks(const std::array<cv::Affine3d, 3>& desks);
  void Measure(const cv::Mat& image,
               const OASIS::CONES::Exposure& s,
               std::span<const cv::Affine3d> desks);

private:
  struct Impl;
  std::unique_ptr<Impl> m_impl;
};
} // namespace oasis_visualization
