/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "camera/Frame.hpp"
#include "camera/Timing.hpp"

#ifdef __APPLE__
#include "camera/avfoundation/Hevc.hpp"

#include <ffmpeg_image_transport_msgs/msg/ffmpeg_packet.hpp>
#endif

#include <camera_info_manager/camera_info_manager.hpp>
#include <image_transport/image_transport.hpp>
#include <oasis_msgs/msg/nv12_metadata.hpp>
#include <rclcpp/rclcpp.hpp>

namespace OASIS::ROS
{
// Own outside the node so ROS callback-group weak references expire first
image_transport::PubLoaderPtr MakeCameraPluginLoader();
std::string CalibrationName(const std::string& uid, const std::string& configured);

// All publications for a single acquired frame share geometry and header
class CameraPublisher
{
public:
  CameraPublisher(rclcpp::Node& node,
                  Camera::CaptureConfig config,
                  image_transport::PubLoaderPtr loader);
  // Optional nonblocking handoff before conversion, with the same calibration
  using Tap = std::function<void(std::shared_ptr<const Camera::Frame>,
                                 const sensor_msgs::msg::CameraInfo&)>;
  void SetTap(Tap tap) { m_tap = std::move(tap); }
  // Pass ownership to release the camera sample immediately after conversion
  void Publish(std::shared_ptr<const Camera::Frame> frame,
               Camera::PublicationTiming* timing = nullptr);
  std::atomic<uint64_t> nativeCount{}, bgrCount{}, conversions{}, metadataCount{}, infoCount{};
  // Last completed publication age in milliseconds
  std::atomic<double> ageMs{};

private:
  Tap m_tap;
  rclcpp::Node& m_node;
  Camera::CaptureConfig m_config;
  std::string m_frameId;
  std::string m_override;
  std::unique_ptr<camera_info_manager::CameraInfoManager> m_manager;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr m_nv12;
  rclcpp::Publisher<oasis_msgs::msg::Nv12Metadata>::SharedPtr m_metadata;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr m_info;
  image_transport::Publisher m_bgr;
  Camera::BgrConverter m_converter;
  // Retained only for the encoder-only path. ROS owns transported images
  std::vector<uint8_t> m_scratch;
#ifdef __APPLE__
  using Packet = ffmpeg_image_transport_msgs::msg::FFMPEGPacket;
  rclcpp::Publisher<Packet>::SharedPtr m_hevc;
  std::unique_ptr<Camera::Hevc> m_encoder;
  int m_bitRate{};
  int64_t m_pts{};
#endif
};
} // namespace OASIS::ROS
