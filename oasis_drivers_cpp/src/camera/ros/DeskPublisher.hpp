/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera/avfoundation/Capture.hpp"

#include <deque>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/string.hpp>

namespace OASIS::ROS
{
// One replaceable camera buffer plus at most one held while packing.
// The worker alone owns registration, detection and ROS publication.
class DeskPublisher
{
public:
  using Info = sensor_msgs::msg::CameraInfo;
  using String = std_msgs::msg::String;
  DeskPublisher(rclcpp::Node& node, const std::string& survey, const Camera::CaptureStats& stats);
  ~DeskPublisher();
  void Offer(std::shared_ptr<const Camera::Frame> frame, const Info& info);

private:
  struct Input
  {
    std::shared_ptr<const Camera::Frame> frame; // Original sample before encoding
    Info info; // Exact camera calibration from the same publisher
    int64_t available{}; // Handoff time in steady ns
  };
  void Run();
  rclcpp::Node& m_node;
  const Camera::CaptureStats& m_stats;
  std::mutex m_mutex;
  std::condition_variable m_ready;
  std::optional<Input> m_next;
  std::deque<std::pair<int64_t, std::string>> m_fixes;
  std::atomic<uint64_t> m_displaced{}, m_lost{};
  bool m_stop{};
  rclcpp::Publisher<String>::SharedPtr m_publisher;
  rclcpp::Subscription<String>::SharedPtr m_registration;
  struct Worker;
  std::unique_ptr<Worker> m_worker;
  std::thread m_thread;
};
} // namespace OASIS::ROS
