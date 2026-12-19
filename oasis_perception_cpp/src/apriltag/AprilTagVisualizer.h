/*
 *  Copyright (C) 2025-2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <array>
#include <deque>
#include <memory>

#include <apriltag_msgs/msg/april_tag_detection_array.hpp>
#include <opencv2/core.hpp>
#include <rclcpp/logger.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

namespace OASIS
{

class AprilTagGenerator;

class AprilTagVisualizer
{
public:
  explicit AprilTagVisualizer(const rclcpp::Logger& logger);
  ~AprilTagVisualizer();

  sensor_msgs::msg::Image::SharedPtr ProcessImage(const sensor_msgs::msg::Image& imageMsg);
  void ProcessDetections(const apriltag_msgs::msg::AprilTagDetectionArray::ConstSharedPtr& msg);
  void RenderDetections(cv::Mat& image, const std_msgs::msg::Header& cameraHeader);

private:
  static std::array<cv::Point2f, 4> ToCvCorners(
      const std::array<apriltag_msgs::msg::Point, 4>& corners);

  void DrawTag(cv::Mat& image, const apriltag_msgs::msg::AprilTagDetection& tag, bool held);

  rclcpp::Logger m_logger;
  std::unique_ptr<AprilTagGenerator> m_tagGenerator;
  std::deque<apriltag_msgs::msg::AprilTagDetectionArray::ConstSharedPtr> m_detectionHistory;
};

} // namespace OASIS
