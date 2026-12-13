/*
 *  Copyright (C) 2025-2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */
#pragma once

#include <memory>

#include <oasis_msgs/msg/combined_pose_array.hpp>
#include <oasis_msgs/msg/pose_landmarks_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace oasis_perception
{
class PoseLandmarker;

class PoseLandmarkerNode
{
public:
  explicit PoseLandmarkerNode(rclcpp::Node& node);
  ~PoseLandmarkerNode();

  bool Start();
  void Stop();

private:
  using Image = sensor_msgs::msg::Image;
  using Combined = oasis_msgs::msg::CombinedPoseArray;
  using Bodies = oasis_msgs::msg::PoseLandmarksArray;

  void UpdateSubscription();
  void OnImage(const Image::ConstSharedPtr& image);

  rclcpp::Node& m_node;
  std::unique_ptr<PoseLandmarker> m_landmarker;
  rclcpp::Publisher<Combined>::SharedPtr m_combined;
  rclcpp::Publisher<Bodies>::SharedPtr m_bodies;
  rclcpp::Subscription<Image>::SharedPtr m_input;
  rclcpp::TimerBase::SharedPtr m_demandTimer;
};
} // namespace oasis_perception
