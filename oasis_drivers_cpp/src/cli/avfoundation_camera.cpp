/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "nodes/AvFoundationCameraNode.hpp"

#include <iostream>
#include <string_view>

#include <rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp>
#include <rclcpp_components/component_manager_isolated.hpp>

namespace
{
using IsolatedManager =
    rclcpp_components::ComponentManagerIsolated<rclcpp::executors::EventsCBGExecutor>;

// AVFoundation session control and workspace notifications belong on the main
// thread. Keep inference and rendering on independent event executors.
class CameraContainer final : public IsolatedManager
{
public:
  CameraContainer() : IsolatedManager(rclcpp::ExecutorOptions(), 2) {}

private:
  bool IsCamera(uint64_t id)
  {
    const auto node = node_wrappers_.at(id).get_node_base_interface();
    return std::string_view(node->get_name()) == OASIS::ROS::AvFoundationCameraNode::NAME;
  }

  void add_node_to_executor(uint64_t id) override
  {
    if (IsCamera(id))
      ComponentManager::add_node_to_executor(id);
    else
      IsolatedManager::add_node_to_executor(id);
  }

  void remove_node_from_executor(uint64_t id) override
  {
    if (IsCamera(id))
      ComponentManager::remove_node_from_executor(id);
    else
      IsolatedManager::remove_node_from_executor(id);
  }
};
} // namespace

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
    rclcpp::init(argc, argv);
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    image_transport::PubLoaderPtr loader;
    std::shared_ptr<rclcpp::Node> node;
    auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    if (args.size() == 2 && args[1] == "--container")
    {
      auto container = std::make_shared<CameraContainer>();
      container->set_executor(executor);
      node = std::move(container);
    }
    else
    {
      loader = OASIS::ROS::MakeCameraPluginLoader();
      node = std::make_shared<OASIS::ROS::AvFoundationCameraNode>(loader);
    }
    executor->add_node(node);
    while (rclcpp::ok())
    {
      executor->spin_some();
      OASIS::Camera::PumpCameraEvents();
    }
    executor->remove_node(node);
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
