/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "nodes/AvFoundationCameraNode.hpp"

#include <iostream>

int main(int argc, char** argv)
{
  try
  {
    if (argc > 1 &&
        (std::string(argv[1]) == "--list-devices" || std::string(argv[1]) == "--list-modes"))
    {
      if (argc > 3)
        throw std::invalid_argument("Usage: avfoundation_camera --list-modes [UID]");
      OASIS::Camera::ListDevices(std::cout, std::string(argv[1]) == "--list-modes",
                                 argc == 3 ? argv[2] : "");
      return 0;
    }
    // The managed arm64 Fast DDS shared-memory initializer can fault before
    // rcl_node_init returns. Respect operator-provided transport profiles.
    if (!std::getenv("FASTDDS_DEFAULT_PROFILES_FILE") &&
        !std::getenv("FASTRTPS_DEFAULT_PROFILES_FILE"))
      setenv("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4", 0);
    rclcpp::init(argc, argv);
    auto loader = OASIS::ROS::MakeCameraPluginLoader();
    auto node = std::make_shared<OASIS::ROS::AvFoundationCameraNode>(loader);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok())
    {
      executor.spin_some();
      OASIS::Camera::PumpCameraEvents();
    }
    executor.remove_node(node);
  }
  catch (const std::exception& e)
  {
    std::cerr << "avfoundation_camera: " << e.what() << '\n';
    if (rclcpp::ok())
      rclcpp::shutdown();
    return 1;
  }
  if (rclcpp::ok())
    rclcpp::shutdown();
  return 0;
}
