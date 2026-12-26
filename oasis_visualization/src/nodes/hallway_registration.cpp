/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/messages.hpp"
#include "train/registration.hpp"

#include <memory>
#include <optional>

#include <apriltag_msgs/msg/april_tag_detection_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace oasis_visualization
{
using namespace OASIS::TRAIN;

class HallwayRegistration final : public rclcpp::Node
{
  using Tags = apriltag_msgs::msg::AprilTagDetectionArray;
  using Camera = geometry_msgs::msg::PoseWithCovarianceStamped;

public:
  explicit HallwayRegistration(const rclcpp::NodeOptions& options)
    : Node("hallway_registration", options), m_scene(SurveyPath())
  {
    m_camera = create_publisher<Camera>("/oasis/hallway/optical_pose", 5);
    m_tags = create_subscription<Tags>("apriltags", rclcpp::SensorDataQoS(),
                                       [this](Tags::ConstSharedPtr msg) { Register(*msg); });
  }

private:
  void Register(const Tags& msg)
  {
    const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    if (msg.header.frame_id != "kinect2_rgb_optical_frame" || stamp <= m_last)
      return;
    m_last = stamp;
    Corners corners(m_scene.prints.size());
    for (const auto& d : msg.detections)
    {
      const auto slot = m_scene.Find(d.family, d.id);
      if (!slot || d.hamming < 0 || d.hamming > 2 || !m_scene.prints[*slot].reference)
        continue;
      if (corners[*slot])
        return;
      auto& quad = corners[*slot].emplace();
      for (size_t i = 0; i < 4; ++i)
        quad[i] = {d.corners[i].x - .5, d.corners[i].y - .5};
    }
    try
    {
      const auto pose = RegisterHallway(m_scene, corners, m_previous);
      if (pose)
        m_previous = pose;
      else if (!m_previous || !ConfirmsHallway(m_scene, corners, *m_previous))
        return;

      // A partial view can confirm the last transform at this exposure.
      // Double the survey sigmas without a fresh multi-print baseline.
      const double scale = pose ? 1. : 2.;
      Camera observation;
      observation.header = msg.header;
      observation.header.frame_id = BASE_FRAME;
      const cv::Matx33d covariance(.0033, 0, 0, 0, .0027, 0, 0, 0, .0019);
      const auto axes = m_scene.fromPrint.rotation();
      observation.pose = Distribution(m_previous->inv(),
                                      axes * covariance * axes.t() * (scale * scale), .025 * scale);
      m_camera->publish(observation);
    }
    catch (const cv::Exception& e)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Hallway registration skipped: %s",
                           e.what());
    }
  }
  Scene m_scene;
  int64_t m_last{};
  std::optional<cv::Affine3d> m_previous;
  rclcpp::Publisher<Camera>::SharedPtr m_camera;
  rclcpp::Subscription<Tags>::SharedPtr m_tags;
};
} // namespace oasis_visualization
RCLCPP_COMPONENTS_REGISTER_NODE(oasis_visualization::HallwayRegistration)
