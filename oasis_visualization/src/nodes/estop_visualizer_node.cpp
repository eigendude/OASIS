/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "nodes/estop_visualizer_node.hpp"

#include <stdexcept>
#include <string>

namespace OASIS::Visualization
{
using namespace std::chrono_literals;

EstopVisualizerNode::EstopVisualizerNode(const rclcpp::NodeOptions& options)
  : Node("estop_visualizer", options)
{
  // Calibration and wiring are loaded at startup and fixed while lines are held
  rcl_interfaces::msg::ParameterDescriptor startup;
  startup.read_only = true;
  const auto mode = declare_parameter<std::string>("mode", "discovery", startup);
  if (mode == "helipad")
    mode_ = EstopMode::Helipad;
  else if (mode == "sweep")
    mode_ = EstopMode::Sweep;
  else if (mode == "mapped")
    mode_ = EstopMode::Mapped;
  else if (mode != "discovery")
    throw std::invalid_argument("mode must be discovery, mapped, helipad or sweep");

  EstopConfig config;
  config.press_volts = declare_parameter("press_volts", config.press_volts, startup);
  config.release_volts = declare_parameter("release_volts", config.release_volts, startup);
  config.debounce =
      std::chrono::milliseconds(declare_parameter("debounce_ms", config.debounce.count(), startup));
  config.stale_after = std::chrono::milliseconds(
      declare_parameter("stale_after_ms", config.stale_after.count(), startup));
  if (mode_ == EstopMode::Helipad)
    config.period_seconds = EstopConfig::helipad_period_seconds;
  else if (mode_ == EstopMode::Sweep)
    config.period_seconds = EstopConfig::sweep_period_seconds;
  config.period_seconds = declare_parameter("period_seconds", config.period_seconds, startup);
  visualizer_ = std::make_unique<EstopVisualizer>(config);
  stale_after_ = config.stale_after;

  const auto verified = declare_parameter("verified_gpios", std::vector<std::int64_t>{}, startup);
  const auto mapped = declare_parameter("mapped_gpios", std::vector<std::int64_t>{}, startup);
  const bool uses_mapping = mode_ != EstopMode::Discovery;
  if (uses_mapping && mapped.size() != Brightness{}.size())
    throw std::invalid_argument(
        "mapped, helipad and sweep modes require left, center and right BCM offsets");

  gpio_ = MakeBcmGpioLines();
  output_ = std::make_unique<LedOutput>(*gpio_, verified,
                                        uses_mapping ? mapped : std::vector<std::int64_t>{});
  if (declare_parameter("start_active", false, startup))
    visualizer_->SetActive(true, std::chrono::steady_clock::now());
  RCLCPP_INFO(get_logger(), "%s mode, %zu verified GPIOs", mode.c_str(), verified.size());

  // At 50 Hz, 25 samples cover the default 500 ms freshness limit. Keep both
  // edges of a short tap if the executor briefly falls behind.
  constexpr std::size_t ir_history = 25;
  subscription_ = create_subscription<std_msgs::msg::Float32>(
      "ir_volts", rclcpp::SensorDataQoS().keep_last(ir_history),
      [this](const std_msgs::msg::Float32& msg, const rclcpp::MessageInfo& info)
      { OnVoltage(msg, info); });
  // Refresh duty targets at 50 Hz independently of the PWM carrier and IR rate
  timer_ = create_wall_timer(20ms, [this] { Render(); });
}

void EstopVisualizerNode::OnVoltage(const std_msgs::msg::Float32& msg,
                                    const rclcpp::MessageInfo& info)
{
  const auto stamp = info.get_rmw_message_info().source_timestamp;
  // The local DDS bridge time-stamps publications in system-clock nanoseconds.
  // Reject old/duplicate deliveries before translating age to the steady clock.
  const auto wall = std::chrono::system_clock::now().time_since_epoch();
  const auto now = std::chrono::steady_clock::now();
  if (stamp <= last_source_stamp_ || std::chrono::nanoseconds(stamp) > wall)
    return;
  const auto age = wall - std::chrono::nanoseconds(stamp);
  if (age > stale_after_)
    return;
  last_source_stamp_ = stamp;
  const TapGesture gesture = visualizer_->Update(
      msg.data, now - std::chrono::duration_cast<std::chrono::steady_clock::duration>(age), now);
  if (gesture == TapGesture::SingleTap)
  {
    RCLCPP_INFO(get_logger(), "E-stop indication %s", visualizer_->Active() ? "on" : "off");
    Render();
  }
  else if (gesture == TapGesture::DoubleTap)
    RCLCPP_DEBUG(get_logger(), "Double tap");
}

void EstopVisualizerNode::Render()
{
  if (!output_)
    return;
  try
  {
    output_->SetBrightness(visualizer_->Render(std::chrono::steady_clock::now(), mode_));
  }
  catch (const std::exception& error)
  {
    RCLCPP_ERROR(get_logger(), "LED output stopped: %s", error.what());
    output_.reset();
  }
}
} // namespace OASIS::Visualization
