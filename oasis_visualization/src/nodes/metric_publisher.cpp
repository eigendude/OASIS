/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "depth/metric.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace oasis_visualization
{
using namespace OASIS::DEPTH;
using namespace std::chrono_literals;

// Share the bridge's registered raster in its own container. The ordinary
// compressedDepth publisher remains available to independent recorders.
class MetricPublisher final : public rclcpp::Node
{
  using Image = sensor_msgs::msg::Image;
  using Packet = sensor_msgs::msg::CompressedImage;

public:
  explicit MetricPublisher(const rclcpp::NodeOptions& options) : Node("metric_depth", options)
  {
    m_out = create_publisher<Packet>("image_depth_rect/metric_qhd_v1", rclcpp::QoS(4).reliable());
    // The default mutually exclusive callback group also serializes encoding
    m_demand = create_wall_timer(100ms,
                                 [this]
                                 {
                                   if (!m_out->get_subscription_count())
                                     m_in.reset();
                                   else if (!m_in)
                                     m_in = create_subscription<Image>(
                                         "image_depth_rect", rclcpp::QoS(4).reliable(),
                                         [this](Image::ConstSharedPtr image) { Publish(*image); });
                                 });
  }

private:
  void Publish(const Image& image)
  {
    if (!m_out->get_subscription_count())
      return;
    if (image.encoding != "16UC1" || image.width != WIDTH || image.height != HEIGHT ||
        image.step != 2 * WIDTH || image.is_bigendian ||
        image.header.frame_id != "kinect2_rgb_optical_frame" || image.header.stamp.sec < 0 ||
        image.header.stamp.nanosec >= 1000000000u ||
        !m_encoder.Encode(image.data, rclcpp::Time(image.header.stamp).nanoseconds(),
                          m_packet.data))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Unavailable registered depth at %d.%09u", image.header.stamp.sec,
                           image.header.stamp.nanosec);
      return;
    }
    m_packet.format = FORMAT;
    m_packet.header = image.header;
    m_out->publish(m_packet);
  }
  Encoder m_encoder;
  Packet m_packet;
  rclcpp::Publisher<Packet>::SharedPtr m_out;
  rclcpp::Subscription<Image>::SharedPtr m_in;
  rclcpp::TimerBase::SharedPtr m_demand;
};
} // namespace oasis_visualization
RCLCPP_COMPONENTS_REGISTER_NODE(oasis_visualization::MetricPublisher)
