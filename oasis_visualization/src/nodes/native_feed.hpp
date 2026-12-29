/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "train/native_wire.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace oasis_visualization
{
class NativeFeed
{
public:
  using History = OASIS::TRAIN::OpticalHistory;
  using Event = OASIS::TRAIN::OpticalEvent;
  using Apply = std::function<bool(const Event&, bool, int64_t)>;
  using Cancel = std::function<void(uint8_t, int64_t, const char*)>;

  NativeFeed(rclcpp::Node& node, const History& initial, Apply apply, Cancel cancel);
  void Reset(const History& initial);
  void Legacy(const Event& event);
  void Withdraw(uint8_t bit, int64_t from, int64_t through);
  void Query(int64_t ns);

private:
  using Text = std_msgs::msg::String;
  struct Source
  {
    std::string name, calibration, background;
    OASIS::TRAIN::NativeLifetime life;
    uint64_t count{}, incorporated{};
  };
  void Receive(uint8_t mask, const Text& m, const rclcpp::MessageInfo& info);
  void Report(const std::string& data);

  rclcpp::Node& m_node;
  Apply m_apply;
  Cancel m_cancel;
  std::string m_survey, m_geometry;
  OASIS::TRAIN::NativeHistory m_trial;
  std::map<uint8_t, Source> m_sources;
  std::vector<rclcpp::Subscription<Text>::SharedPtr> m_subs;
  rclcpp::Publisher<Text>::SharedPtr m_log;
};
} // namespace oasis_visualization
