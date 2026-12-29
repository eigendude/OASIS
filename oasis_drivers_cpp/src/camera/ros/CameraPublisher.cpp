/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera/ros/CameraPublisher.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

#include <image_transport/publisher_plugin.hpp>
#include <pluginlib/class_loader.hpp>

namespace OASIS::ROS
{
using Image = sensor_msgs::msg::Image;
using Meta = oasis_msgs::msg::Nv12Metadata;
using Info = sensor_msgs::msg::CameraInfo;

image_transport::PubLoaderPtr MakeCameraPluginLoader()
{
  return std::make_shared<image_transport::PubLoader>("image_transport",
                                                      "image_transport::PublisherPlugin");
}

std::string CalibrationName(const std::string& uid, const std::string& configured)
{
  if (!configured.empty())
    return configured;
  if (uid.empty())
    return "macbook";
  // Hex encodes arbitrary UID bytes reversibly using valid camera-name symbols
  std::ostringstream name;
  name << "uid_" << std::hex << std::setfill('0');
  for (unsigned char c : uid)
    name << std::setw(2) << static_cast<unsigned>(c);
  return name.str();
}

CameraPublisher::CameraPublisher(rclcpp::Node& node,
                                 Camera::CaptureConfig config,
                                 image_transport::PubLoaderPtr loader)
  : m_node(node), m_config(std::move(config))
{
  rcl_interfaces::msg::ParameterDescriptor startup;
  startup.read_only = true;
  m_frameId = node.declare_parameter("frame_id", "camera_link", startup);
  m_override = node.declare_parameter("matrix_override", "", startup);
  Camera::Interpret({}, m_override);
  if (m_frameId.empty())
    throw std::invalid_argument("frame_id must contain a TF frame name");
  const auto name =
      CalibrationName(m_config.uid, node.declare_parameter("calibration_name", "", startup));
  const auto url = node.declare_parameter("calibration_url", "", startup);
  const auto ns = std::string(node.get_namespace());
  m_manager = std::make_unique<camera_info_manager::CameraInfoManager>(
      node.get_node_base_interface(), node.get_node_services_interface(),
      node.get_node_logging_interface(), name, url, rclcpp::ServicesQoS(), ns == "/" ? "" : ns);
  if (!m_manager->setCameraName(name) || !m_manager->validateURL(url))
    throw std::invalid_argument("Invalid calibration_name or calibration_url");
  m_manager->loadCameraInfo(url);
  const auto depth = node.declare_parameter<int>("qos_depth", 1, startup);
  if (depth < 1 || depth > INT32_MAX)
    throw std::invalid_argument("qos_depth must be a positive 32-bit integer");
  rclcpp::QoS qos(depth);
  if (node.declare_parameter("transient_local", false, startup))
    qos.transient_local();
  else
    qos.durability_volatile();
  if (node.declare_parameter("reliable", true, startup))
    qos.reliable();
  else
    qos.best_effort();
  m_nv12 = node.create_publisher<Image>("image_nv12", qos);
  m_metadata = node.create_publisher<Meta>("image_nv12_metadata", qos);
  m_info = node.create_publisher<Info>("camera_info", qos);
  node.declare_parameter<std::vector<std::string>>(
      "image_raw.enable_pub_plugins", {"image_transport/raw", "image_transport/compressed"},
      startup);
  const auto quality =
      node.declare_parameter<int>("image_raw.compressed.jpeg_quality", 80, startup);
  if (quality < 1 || quality > 100)
    throw std::invalid_argument("image_raw.compressed.jpeg_quality must be 1..100");
#ifdef __APPLE__
  m_bitRate = node.declare_parameter<int>("native_hevc_bit_rate", 0, startup);
  if (m_bitRate > 0)
  {
    const auto plugins = node.get_parameter("image_raw.enable_pub_plugins").as_string_array();
    if (std::find(plugins.begin(), plugins.end(), "image_transport/h265") != plugins.end())
      throw std::invalid_argument("Choose a single HEVC camera publisher");
    m_hevc = node.create_publisher<Packet>("image_raw/h265", qos);
  }
#endif
  m_bgr = image_transport::Publisher(node, "image_raw", std::move(loader), qos);
}

void CameraPublisher::Publish(std::shared_ptr<const Camera::Frame> frame,
                              Camera::PublicationTiming* timing)
{
  const bool native = m_nv12->get_subscription_count() > 0;
  const bool meta = m_metadata->get_subscription_count() > 0;
  const bool info = m_info->get_subscription_count() > 0;
  // image_transport sums the raw and every enabled transport's subscriptions
  const bool transport = m_bgr.getNumSubscribers() > 0;
  bool compatible = transport;
#ifdef __APPLE__
  const auto readers =
      m_hevc ? m_hevc->get_subscription_count() + m_hevc->get_intra_process_subscription_count()
             : 0;
  if (timing)
    timing->readers = readers;
  const bool encode = readers > 0;
  compatible |= encode;
#endif
  Info snapshot;
  if (m_tap)
  {
    snapshot = m_manager->getCameraInfo();
    snapshot.header.frame_id = m_frameId;
    snapshot.header.stamp = rclcpp::Time(frame->stamp);
    try
    {
      m_tap(frame, snapshot);
    }
    catch (const std::exception& e)
    {
      RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000, "Camera tap: %s",
                           e.what());
    }
  }
  if (!(native || meta || info || compatible))
  {
    frame.reset();
    if (timing)
      timing->released = Camera::Tick();
    return;
  }

  std_msgs::msg::Header header;
  header.frame_id = m_frameId;
  header.stamp = rclcpp::Time(frame->stamp);
  Camera::Color color{};
  Camera::Interpretation interpretation;
  if (meta || compatible)
  {
    color = frame->GetColor();
    interpretation = Camera::Interpret(color, m_override);
    if (compatible && interpretation.matrix.empty())
    {
      RCLCPP_ERROR_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000,
                            "BGR unavailable: matrix='%s' transfer='%s'. For known SDR matrix set "
                            "matrix_override to 601 or 709 at startup.",
                            color.matrix.c_str(), color.transfer.c_str());
      compatible = false;
    }
  }
  Image nv12, bgr;
  auto prepare = [&](Image& message, const char* encoding, uint32_t step, size_t size)
  {
    message.header = header;
    message.width = m_config.width;
    message.height = m_config.height;
    message.encoding = encoding;
    message.step = step;
    message.data.resize(size);
  };
  if (timing)
    timing->pixels = Camera::Tick();
  if (native)
    prepare(nv12, "nv12", m_config.width, Camera::PackedSize(m_config.width, m_config.height));
  if (compatible && transport)
    prepare(bgr, "bgr8", 3 * m_config.width, Camera::BgrSize(m_config.width, m_config.height));
  if (compatible && !transport)
    m_scratch.resize(Camera::BgrSize(m_config.width, m_config.height));
  auto pixels = compatible && !transport ? std::span<uint8_t>(m_scratch)
                                         : std::span<uint8_t>(bgr.data.data(), bgr.data.size());
  if (native || compatible)
    frame->Write(nv12.data, pixels, m_converter, interpretation);
  if (timing)
    timing->converted = Camera::Tick();
  const auto stamp = frame->stamp;
  frame.reset();
  if (timing)
    timing->released = Camera::Tick();
  if (native)
  {
    m_nv12->publish(nv12);
    ++nativeCount;
  }
  if (meta)
  {
    Meta message;
    message.header = header;
    message.pixel_format = color.fullRange ? "420f" : "420v";
    message.range = color.fullRange ? "full" : "video";
    message.matrix = color.matrix;
    message.primaries = color.primaries;
    message.transfer = color.transfer;
    message.chroma_top = color.chromaTop;
    message.chroma_bottom = color.chromaBottom;
    message.conversion_matrix = interpretation.matrix;
    message.conversion_matrix_source = interpretation.source;
    if (timing)
      timing->meta = Camera::Tick();
    m_metadata->publish(message);
    if (timing)
      timing->metadataEnd = Camera::Tick();
    ++metadataCount;
  }
  if (info)
  {
    Info message = m_tap ? std::move(snapshot) : m_manager->getCameraInfo();
    const auto finite = [](const auto& coefficients)
    {
      return std::all_of(coefficients.begin(), coefficients.end(),
                         [](double v) { return std::isfinite(v); });
    };
    if (message.width != static_cast<uint32_t>(m_config.width) ||
        message.height != static_cast<uint32_t>(m_config.height) ||
        !(message.k[0] > 0 && message.k[4] > 0) || !finite(message.k) || !finite(message.r) ||
        !finite(message.p) || !finite(message.d))
    {
      if (message.k[0] != 0)
        RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 10000,
                             "Ignoring invalid or mismatched calibration for %ux%u", message.width,
                             message.height);
      message = Info{};
      message.width = m_config.width;
      message.height = m_config.height;
    }
    message.header = header;
    if (timing)
      timing->info = Camera::Tick();
    m_info->publish(message);
    if (timing)
      timing->infoEnd = Camera::Tick();
    ++infoCount;
  }
  if (compatible)
  {
    ++conversions;
#ifdef __APPLE__
    if (encode)
    {
      try
      {
        if (!m_encoder)
          m_encoder = std::make_unique<Camera::Hevc>(m_config.width, m_config.height, m_bitRate);
        auto packet = std::make_unique<Packet>();
        packet->header = header;
        packet->width = m_config.width;
        packet->height = m_config.height;
        packet->encoding = "hevc;yuv420p;bgr8;bgr8";
        packet->flags = 1; // AV_PKT_FLAG_KEY
        packet->pts = m_pts++;
        if (timing)
        {
          timing->pts = packet->pts;
          timing->encode = Camera::Tick();
        }
        packet->data = m_encoder->Encode(pixels, packet->pts, timing);
        if (timing)
        {
          timing->bytes = packet->data.size();
          timing->packet = Camera::Tick();
        }
        m_hevc->publish(std::move(packet));
        if (timing)
          timing->packetEnd = Camera::Tick();
      }
      catch (const std::exception& error)
      {
        m_encoder.reset();
        RCLCPP_ERROR_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000,
                              "HEVC publication failed: %s", error.what());
      }
    }
#endif
    if (transport)
    {
      m_bgr.publish(std::make_unique<Image>(std::move(bgr)));
      ++bgrCount;
    }
  }
  // One million nanoseconds per millisecond
  ageMs = (m_node.now().nanoseconds() - stamp) / 1.0e6;
}
} // namespace OASIS::ROS
