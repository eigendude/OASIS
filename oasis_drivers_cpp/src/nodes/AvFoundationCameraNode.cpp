/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "nodes/AvFoundationCameraNode.hpp"

#include "camera/ros/DeskPublisher.hpp"

namespace OASIS::ROS
{
using namespace std::chrono_literals;

AvFoundationCameraNode::AvFoundationCameraNode(image_transport::PubLoaderPtr loader,
                                               const rclcpp::NodeOptions& options)
  : Node(NAME, options)
{
  if (get_parameter("use_sim_time").as_bool())
    throw std::invalid_argument("AVFoundation acquisition requires use_sim_time=false");
  m_parameters = add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter>& params)
      {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto& p : params)
          if (p.get_name() == "use_sim_time" && p.as_bool())
          {
            result.successful = false;
            result.reason = "AVFoundation acquisition requires system time";
          }
        return result;
      });
  rcl_interfaces::msg::ParameterDescriptor startup;
  startup.read_only = true;
  auto positive = [&](const char* key, int fallback)
  {
    const auto value = declare_parameter(key, fallback, startup);
    if (value < 1 || value > std::numeric_limits<int>::max())
      throw std::invalid_argument(std::string(key) + " must be a positive 32-bit integer");
    return static_cast<int>(value);
  };
  Camera::CaptureConfig config{declare_parameter("device_uid", "", startup),
                               positive("width", 1280), positive("height", 720),
                               positive("fps", 15),
                               declare_parameter("pixel_format", "auto", startup)};
  if (config.pixelFormat != "auto" && config.pixelFormat != "420v" && config.pixelFormat != "420f")
    throw std::invalid_argument("pixel_format must be auto, 420v or 420f");
  Camera::PackedSize(config.width, config.height);
  Camera::BgrSize(config.width, config.height);
  m_publisher = std::make_unique<CameraPublisher>(*this, config, std::move(loader));
  m_capture = std::make_unique<Camera::Capture>(
      config, [this] { return now().nanoseconds(); },
      [this](const auto& state)
      {
        m_state = state;
        RCLCPP_INFO(get_logger(), "%s", state.c_str());
      });
  const auto survey = declare_parameter("desk_survey", "", startup);
  if (!survey.empty())
  {
    try
    {
      if (std::string(get_namespace()) != "/oasis/desk" || config.width != 1920 ||
          config.height != 1080 || !config.uid.empty())
        throw std::invalid_argument("Expected the built-in HD Desk camera");
      m_desk = std::make_unique<DeskPublisher>(*this, survey, m_capture->stats);
      m_publisher->SetTap([this](auto frame, const auto& info)
                          { m_desk->Offer(std::move(frame), info); });
      RCLCPP_INFO(get_logger(), "Native Desk optical shadow enabled with %s", survey.c_str());
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(get_logger(), "Native Desk optical shadow disabled: %s", e.what());
    }
  }
  declare_parameter("trace_frames", false);
  m_poll = create_wall_timer(100ms,
                             [this]
                             {
                               auto path =
                                   m_capture->trace.Poll(get_parameter("trace_frames").as_bool());
                               if (!path.empty())
                                 RCLCPP_INFO(get_logger(), "Camera trace %s", path.c_str());
                               m_capture->Poll();
                             });
  declare_parameter("log_statistics", false);
  m_status = create_wall_timer(
      5s,
      [this]
      {
        if (!get_parameter("log_statistics").as_bool())
          return;

        const auto& s = m_capture->stats;
        RCLCPP_INFO_STREAM(
            get_logger(),
            "state=" << m_state << " captured=" << s.captured << " av_drops=" << s.dropped
                     << " late=" << s.late << " buffers=" << s.buffers
                     << " discontinuities=" << s.discontinuities << " gaps=" << s.gaps
                     << " callback_age_ns=" << s.ageNs << " trace_lost="
                     << m_capture->trace.samples.lost + m_capture->trace.publications.lost
                     << " trace_errors=" << m_capture->trace.errors << " replaced=" << s.replaced
                     << " invalid_format=" << s.invalidFormat << " invalid_pts=" << s.invalidTime
                     << " native=" << m_publisher->nativeCount
                     << " metadata=" << m_publisher->metadataCount
                     << " info=" << m_publisher->infoCount << " bgr=" << m_publisher->bgrCount
                     << " conversions=" << m_publisher->conversions
                     << " last_publish_age_ms=" << m_publisher->ageMs);
      });
  m_worker = std::thread(
      [this]
      {
        while (auto frame = m_capture->frames.Take())
        {
          Camera::PublicationTiming row;
          const bool tracing = m_capture->trace.enabled;
          if (tracing)
          {
            row.take = Camera::Tick();
            row.stamp = frame->stamp;
          }
          try
          {
            if (rclcpp::ok())
              m_publisher->Publish(std::move(frame), tracing ? &row : nullptr);
          }
          catch (const std::exception& e)
          {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Frame publication: %s",
                                  e.what());
          }
          if (tracing)
          {
            row.done = Camera::Tick();
            m_capture->trace.publications.Push(row);
          }
        }
      });
}
AvFoundationCameraNode::~AvFoundationCameraNode()
{
  m_capture->Stop();
  m_worker.join();
  m_desk.reset();
  m_capture.reset();
}
} // namespace OASIS::ROS
