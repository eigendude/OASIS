/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include <utility>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace oasis_perception
{
class SlamResolutionRelayComponent : public rclcpp::Node
{
public:
  explicit SlamResolutionRelayComponent(const rclcpp::NodeOptions& options)
    : Node("slam_resolution_relay", options),
      m_posePublisher(create_publisher<Pose>("output/pose", 1)),
      m_cloudPublisher(create_publisher<Cloud>("output/point_cloud", 1)),
      m_poseSubscription(create_subscription<Pose>("input/pose",
                                                   1,
                                                   [this](Pose::UniquePtr pose)
                                                   { m_posePublisher->publish(std::move(pose)); })),
      m_cloudSubscription(create_subscription<Cloud>(
          "input/point_cloud",
          1,
          [this](Cloud::UniquePtr cloud) { m_cloudPublisher->publish(std::move(cloud)); }))
  {
  }

private:
  using Pose = geometry_msgs::msg::PoseStamped;
  using Cloud = sensor_msgs::msg::PointCloud2;

  rclcpp::Publisher<Pose>::SharedPtr m_posePublisher;
  rclcpp::Publisher<Cloud>::SharedPtr m_cloudPublisher;
  rclcpp::Subscription<Pose>::SharedPtr m_poseSubscription;
  rclcpp::Subscription<Cloud>::SharedPtr m_cloudSubscription;
};
} // namespace oasis_perception

RCLCPP_COMPONENTS_REGISTER_NODE(oasis_perception::SlamResolutionRelayComponent)
