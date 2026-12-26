/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "cones/cones.hpp"

#include <array>
#include <memory>

#include <rclcpp/node.hpp>

namespace oasis_visualization
{
class ConePipeline
{
public:
  ConePipeline(rclcpp::Node& node, const std::string& camera, const cv::Matx33d& rectified);
  ~ConePipeline();
  void SetDesks(const std::array<cv::Affine3d, 3>& desks);
  std::vector<OASIS::CONES::Fix> At(int64_t exposure) const;

private:
  struct Impl;
  std::unique_ptr<Impl> m_impl;
};
} // namespace oasis_visualization
