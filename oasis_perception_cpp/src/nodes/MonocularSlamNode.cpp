/*
 *  Copyright (C) 2025-2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "MonocularSlamNode.h"

#include "slam/MonocularSlam.h"

#include <algorithm>
#include <chrono>
#include <functional>
#include <string>
#include <string_view>

#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/qos.hpp>
#include <rmw/qos_profiles.h>
#include <sensor_msgs/image_encodings.hpp>

using namespace OASIS;
using namespace ROS;

namespace
{
// Subscribed topics
constexpr std::string_view IMAGE_TOPIC = "image";

// Published topics
constexpr std::string_view MAP_IMAGE_TOPIC = "slam_map_image";
constexpr std::string_view POINT_CLOUD_TOPIC = "slam_point_cloud";
constexpr std::string_view POSE_TOPIC = "slam_pose";

// Parameters
constexpr std::string_view SYSTEM_ID_PARAMETER = "system_id";
constexpr std::string_view DEFAULT_SYSTEM_ID = "";

constexpr std::string_view IMAGE_TRANSPORT_PARAMETER = "image_transport";
constexpr std::string_view DEFAULT_IMAGE_TRANSPORT = "raw";

constexpr std::string_view VOCABULARY_FILE_PARAMETER = "vocabulary_file";
constexpr std::string_view DEFAULT_VOCABULARY_FILE = "";

constexpr std::string_view SETTINGS_FILE_PARAMETER = "settings_file";
constexpr std::string_view DEFAULT_SETTINGS_FILE = "";
} // namespace

MonocularSlamNode::MonocularSlamNode(rclcpp::Node& node)
  : m_node(node),
    m_logger(std::make_unique<rclcpp::Logger>(node.get_logger())),
    m_imgSubscriber(std::make_unique<image_transport::Subscriber>())
{
  m_node.declare_parameter<std::string>(SYSTEM_ID_PARAMETER.data(), DEFAULT_SYSTEM_ID.data());
  m_node.declare_parameter<std::string>(IMAGE_TRANSPORT_PARAMETER.data(),
                                        DEFAULT_IMAGE_TRANSPORT.data());
  m_node.declare_parameter<std::string>(VOCABULARY_FILE_PARAMETER.data(),
                                        DEFAULT_VOCABULARY_FILE.data());
  m_node.declare_parameter<std::string>(SETTINGS_FILE_PARAMETER.data(),
                                        DEFAULT_SETTINGS_FILE.data());
}

MonocularSlamNode::~MonocularSlamNode() = default;

bool MonocularSlamNode::Initialize()
{
  std::string systemId;
  if (!m_node.get_parameter(SYSTEM_ID_PARAMETER.data(), systemId) || systemId.empty())
  {
    RCLCPP_ERROR(*m_logger, "Missing or empty system ID parameter '%s'",
                 SYSTEM_ID_PARAMETER.data());
    return false;
  }
  RCLCPP_INFO(*m_logger, "System ID: %s", systemId.c_str());

  std::string imageTopic = systemId;
  imageTopic.push_back('_');
  imageTopic.append(IMAGE_TOPIC);
  RCLCPP_INFO(*m_logger, "Image topic: %s", imageTopic.c_str());

  std::string mapImageTopic = systemId;
  mapImageTopic.push_back('_');
  mapImageTopic.append(MAP_IMAGE_TOPIC);
  RCLCPP_INFO(*m_logger, "Map image topic: %s", mapImageTopic.c_str());

  std::string pointCloudTopic = systemId;
  pointCloudTopic.push_back('_');
  pointCloudTopic.append(POINT_CLOUD_TOPIC);
  RCLCPP_INFO(*m_logger, "Point cloud topic: %s", pointCloudTopic.c_str());

  std::string poseTopic = systemId;
  poseTopic.push_back('_');
  poseTopic.append(POSE_TOPIC);
  RCLCPP_INFO(*m_logger, "Pose topic: %s", poseTopic.c_str());

  std::string imageTransport;
  if (!m_node.get_parameter(IMAGE_TRANSPORT_PARAMETER.data(), imageTransport) ||
      imageTransport.empty())
  {
    imageTransport = std::string{DEFAULT_IMAGE_TRANSPORT};
    RCLCPP_WARN(*m_logger, "Image transport parameter '%s' missing or empty, defaulting to '%s'",
                IMAGE_TRANSPORT_PARAMETER.data(), imageTransport.c_str());
  }
  RCLCPP_INFO(*m_logger, "Image transport: %s", imageTransport.c_str());

  std::string vocabularyFile;
  if (!m_node.get_parameter(VOCABULARY_FILE_PARAMETER.data(), vocabularyFile) ||
      vocabularyFile.empty())
  {
    RCLCPP_ERROR(*m_logger, "Vocabulary parameter '%s' missing or empty",
                 VOCABULARY_FILE_PARAMETER.data());
    return false;
  }
  RCLCPP_INFO(*m_logger, "ORB_SLAM3 vocabulary file: %s", vocabularyFile.c_str());

  std::string settingsFile;
  if (!m_node.get_parameter(SETTINGS_FILE_PARAMETER.data(), settingsFile) || settingsFile.empty())
  {
    RCLCPP_ERROR(*m_logger, "Settings parameter '%s' missing or empty",
                 SETTINGS_FILE_PARAMETER.data());
    return false;
  }
  RCLCPP_INFO(*m_logger, "ORB_SLAM3 settings file: %s", settingsFile.c_str());

  m_imageTopic = imageTopic;
  m_imageTransport = imageTransport;
  if (m_node.declare_parameter("hud_visibility", false))
  {
    using namespace std::chrono_literals;
    // Keep the vocabulary and map resident. Only the Train HUD opts in.
    m_view = m_node.create_subscription<std_msgs::msg::String>(
        "/oasis/train_hud/visible", 1,
        [this](const std_msgs::msg::String& message)
        {
          if (message.data == "desk" || message.data == "falcon")
            m_hiddenUntil = std::chrono::steady_clock::now() + 1s;
          else
          {
            m_hiddenUntil = {};
            UpdateInput();
          }
        });
    m_demand = m_node.create_wall_timer(200ms, [this] { UpdateInput(); });
  }

  m_monocularSlam = std::make_unique<SLAM::MonocularSlam>(m_node, pointCloudTopic, poseTopic);
  if (!m_monocularSlam->Initialize(vocabularyFile, settingsFile))
  {
    RCLCPP_ERROR(*m_logger, "Failed to initialize monocular SLAM");
    return false;
  }

  UpdateInput();
  RCLCPP_INFO(*m_logger, "Started monocular SLAM");

  return true;
}

void MonocularSlamNode::Deinitialize()
{
  m_demand.reset();
  m_view.reset();
  m_imgSubscriber->shutdown();

  m_monocularSlam.reset();
}

bool MonocularSlamNode::HasExternalReader() const
{
  // The HD alias relay and map renderer remain subscribed when hidden.
  // Independent pose, cloud and map readers override the Kodi selection.
  for (const auto& [topic, types] : m_node.get_topic_names_and_types())
  {
    const char* internal = nullptr;
    if (topic == "/oasis/falcon/hd720/slam_pose" || topic == "/oasis/falcon/hd720/slam_point_cloud")
      internal = "slam_resolution_relay_hd720_to_hd";
    else if (topic == "/oasis/falcon/hd/slam_pose" || topic == "/oasis/falcon/hd/slam_point_cloud")
      internal = "map_viz_falcon";
    else if (topic == "/oasis/falcon/hd/slam_map_image" ||
             topic.starts_with("/oasis/falcon/hd/slam_map_image/"))
      internal = topic == "/oasis/falcon/hd/slam_map_image/h265" ? "kodi_megapegasus" : "";
    if (!internal || topic.find("/_buf_") != std::string::npos)
      continue;
    for (const auto& reader : m_node.get_subscriptions_info_by_topic(topic))
      if (reader.node_name() != internal)
        return true;
  }
  return false;
}

void MonocularSlamNode::UpdateInput()
{
  if (std::chrono::steady_clock::now() < m_hiddenUntil && !HasExternalReader())
  {
    if (*m_imgSubscriber)
      m_imgSubscriber->shutdown();
    return;
  }
  if (!*m_imgSubscriber)
    *m_imgSubscriber = image_transport::create_subscription(
        m_node, m_imageTopic,
        [this](const sensor_msgs::msg::Image::ConstSharedPtr& image)
        {
          if (image)
            OnImage(*image);
        },
        m_imageTransport, rclcpp::QoS{1});
}

void MonocularSlamNode::OnImage(const sensor_msgs::msg::Image& imageMsg)
{
  if (m_monocularSlam)
    m_monocularSlam->ReceiveImage(imageMsg);
}
