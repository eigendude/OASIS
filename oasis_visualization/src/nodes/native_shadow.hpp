/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "train/native_history.hpp"

#include <oasis_msgs/msg/optical_measurement.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace oasis_visualization
{
// Optional diagnostic branch. The tracker serializes all optical and
// electrical callbacks. Never publish to operational output topics here.
class NativeShadow
{
public:
  using Packet = oasis_msgs::msg::OpticalMeasurement;
  using Text = std_msgs::msg::String;
  using History = OASIS::TRAIN::OpticalHistory;
  NativeShadow(rclcpp::Node& node,
               const History& initial,
               const std::vector<std::string>& sources,
               std::string survey);
  void Reset(const History& initial);
  void Legacy(const OASIS::TRAIN::OpticalEvent& event);
  void Retract(int64_t ns, uint8_t source);
  void Query(int64_t ns);

private:
  void Receive(const Packet& packet);
  void Send(std::string data);
  rclcpp::Node& m_node;
  std::string m_survey;
  std::map<uint8_t, OASIS::TRAIN::NativeEpoch> m_epochs;
  OASIS::TRAIN::NativeHistory m_history;
  rclcpp::Publisher<Text>::SharedPtr m_output;
  rclcpp::Subscription<Packet>::SharedPtr m_input;
};
} // namespace oasis_visualization
