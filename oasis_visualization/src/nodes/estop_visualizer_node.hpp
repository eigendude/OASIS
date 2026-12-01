/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "estop/estop_visualizer.hpp"
#include "gpio/led_output.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>

namespace OASIS::Visualization
{
class EstopVisualizerNode : public rclcpp::Node
{
public:
  explicit EstopVisualizerNode(const rclcpp::NodeOptions& options);

private:
  void OnVoltage(const std_msgs::msg::Float32& msg, const rclcpp::MessageInfo& info);
  void Render();

  std::unique_ptr<EstopVisualizer> visualizer_;
  std::unique_ptr<GpioLines> gpio_;
  std::unique_ptr<LedOutput> output_;
  std::chrono::milliseconds stale_after_{};
  std::int64_t last_source_stamp_{0};
  EstopMode mode_{EstopMode::Discovery};
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace OASIS::Visualization
