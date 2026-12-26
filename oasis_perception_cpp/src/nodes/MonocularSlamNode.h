/*
 *  Copyright (C) 2025-2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */
#pragma once

#include <chrono>
#include <memory>

#include <image_transport/publisher.hpp>
#include <image_transport/subscriber.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

namespace rclcpp
{
class Logger;
class Node;
} // namespace rclcpp

namespace OASIS
{
namespace SLAM
{
class MonocularSlam;
}

namespace ROS
{
class MonocularSlamNode
{
public:
  MonocularSlamNode(rclcpp::Node& node);
  ~MonocularSlamNode();

  // Lifecycle functions
  bool Initialize();
  void Deinitialize();

private:
  // ROS interface
  bool HasExternalReader() const;
  void UpdateInput();
  void OnImage(const sensor_msgs::msg::Image& imageMsg);

  // Construction parameters
  rclcpp::Node& m_node;

  // ROS parameters
  std::unique_ptr<rclcpp::Logger> m_logger;
  std::unique_ptr<image_transport::Subscriber> m_imgSubscriber;

  std::string m_imageTopic, m_imageTransport;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_view;
  rclcpp::TimerBase::SharedPtr m_demand;
  std::chrono::steady_clock::time_point m_hiddenUntil{};

  // SLAM parameters
  std::unique_ptr<SLAM::MonocularSlam> m_monocularSlam;
};
} // namespace ROS
} // namespace OASIS
