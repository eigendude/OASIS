/*
 *  Copyright (C) 2025-2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */
#pragma once

namespace rclcpp
{
class Node;
}

namespace oasis_perception
{
class HelloWorldNode
{
public:
  HelloWorldNode(rclcpp::Node& node);

  bool Start();
  void Stop() {}

private:
  // Construction parameters
  rclcpp::Node& m_node;
};
} // namespace oasis_perception
