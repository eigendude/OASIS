/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera/avfoundation/Capture.hpp"
#include "camera/ros/CameraPublisher.hpp"

#include <thread>

namespace OASIS::ROS
{
class DeskPublisher;
class AvFoundationCameraNode final : public rclcpp::Node
{
public:
  static constexpr const char* NAME = "avfoundation_camera";

  explicit AvFoundationCameraNode(image_transport::PubLoaderPtr loader,
                                  const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~AvFoundationCameraNode() override;

private:
  std::unique_ptr<CameraPublisher> m_publisher;
  std::unique_ptr<Camera::Capture> m_capture;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr m_parameters;
  rclcpp::TimerBase::SharedPtr m_poll;
  rclcpp::TimerBase::SharedPtr m_status;
  std::unique_ptr<DeskPublisher> m_desk;
  std::thread m_worker;
  std::string m_state;
};
} // namespace OASIS::ROS
