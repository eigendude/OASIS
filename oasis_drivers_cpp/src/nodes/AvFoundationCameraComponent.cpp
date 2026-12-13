/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "nodes/AvFoundationCameraNode.hpp"

#include <rclcpp_components/register_node_macro.hpp>

namespace OASIS::ROS
{
class AvFoundationCameraComponent
{
public:
  explicit AvFoundationCameraComponent(const rclcpp::NodeOptions& options)
    : m_loader(MakeCameraPluginLoader()), m_camera(m_loader, options)
  {
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface()
  {
    return m_camera.get_node_base_interface();
  }

private:
  // Keep image transport plugins loaded through destruction of the ROS node
  image_transport::PubLoaderPtr m_loader;
  AvFoundationCameraNode m_camera;
};
} // namespace OASIS::ROS

RCLCPP_COMPONENTS_REGISTER_NODE(OASIS::ROS::AvFoundationCameraComponent)
