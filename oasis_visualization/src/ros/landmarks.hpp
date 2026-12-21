/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "localization/camera.hpp"
#include "train/messages.hpp"

#include <algorithm>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <oasis_msgs/msg/april_tag_map.hpp>
#include <rclcpp/qos.hpp>

namespace OASIS::LOCALIZATION
{
using Map = oasis_msgs::msg::AprilTagMap;
using Stamped = geometry_msgs::msg::PoseWithCovarianceStamped;

inline rclcpp::QoS MapQuality()
{
  return rclcpp::QoS(1).reliable().transient_local();
}

inline TRAIN::Pose Message(const Estimate& e)
{
  auto out = TRAIN::Distribution(e.pose, cv::Matx33d::zeros(), 0);
  std::copy_n(e.covariance.val, 36, out.covariance.begin());
  return out;
}

inline Cov Axes(const cv::Matx33d& rotation)
{
  Cov out = Cov::zeros();
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      out(i, j) = out(i + 3, j + 3) = rotation(i, j);
  return out;
}

inline Estimate Read(const TRAIN::Pose& pose)
{
  return {TRAIN::Transform(pose), Cov(pose.covariance.data())};
}
} // namespace OASIS::LOCALIZATION
