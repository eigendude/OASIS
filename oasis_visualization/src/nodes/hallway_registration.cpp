/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "ros/landmarks.hpp"
#include "ros/registration_trace.hpp"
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
    m_prediction = create_publisher<Camera>("/oasis/hallway/optical_prediction", 5);
    // Retain roughly 30 seconds at 15 Hz for local incident collection.
    // Slow diagnostic consumers must never block optical evidence.
    m_trace = create_publisher<std_msgs::msg::String>(
        "/oasis/hallway/optical_registration", rclcpp::QoS(450).best_effort().transient_local());
    m_tags =
        create_subscription<Tags>("apriltags", rclcpp::SensorDataQoS(),
                                  [this](Tags::ConstSharedPtr msg, const rclcpp::MessageInfo& info)
                                  { Register(*msg, info); });
  }

private:
  void Register(const Tags& msg, const rclcpp::MessageInfo& info)
  {
    RegistrationTrace trace(msg, now().nanoseconds(), m_last, m_mount.LastFix());
    ++m_callbacks;
    try
    {
      trace.outcome = Process(msg, trace);
    }
    catch (const std::exception& e)
    {
      m_canPredict = false;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Hallway registration skipped: %s",
                           e.what());
    }
    try
    {
      m_trace->publish(trace.Message(info, m_callbacks, m_publications, now().nanoseconds()));
    }
    catch (const std::exception& e)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Hallway trace skipped: %s", e.what());
    }
  }

  std::string_view Process(const Tags& msg, RegistrationTrace& trace)
  {
    const auto stamp = trace.Stamp();
    const auto corners = trace.Select(m_scene);
    if (!trace.ValidStamp())
      return "invalid_stamp";
    if (msg.header.frame_id != "kinect2_rgb_optical_frame")
      return "wrong_frame";
    if (stamp <= m_last)
      return "nonmonotonic";
    m_last = stamp;
    if ((trace.duplicate || trace.screen) &&
        std::count_if(corners.begin(), corners.end(), [](const auto& c) { return bool(c); }) < 2)
    {
      m_canPredict = false;
      return trace.duplicate ? "duplicate" : "screen";
    }
    trace.outcome = "solver_exception";
    OASIS::LOCALIZATION::Estimate posterior;
    const auto pose =
        RegisterHallway(m_scene, corners, m_previous, &posterior, &m_mount, stamp, &trace.fit);
    if (trace.fit.stage != "solver")
    {
      m_canPredict = false;
      return trace.fit.stage;
    }
    trace.report = &m_mount.Report();
    trace.accepted = m_mount.Accepted();
    trace.support = m_mount.LastFix();
    trace.state = int(m_mount.State());
    Camera observation;
    observation.header = msg.header;
    observation.header.frame_id = BASE_FRAME;
    if (!pose)
    {
      if (!trace.fit.slots.empty())
      {
        m_canPredict = false;
        return "solver_rejection";
      }
      // Missing geometry can be predicted only within the original lease.
      // Never bridge a contradictory fit or publish a hold as a measurement.
      if (m_canPredict)
        if (auto prediction = m_mount.Predict(stamp, false, {}))
        {
          trace.outcome = "prediction_publish_error";
          observation.pose = OASIS::LOCALIZATION::Message(*prediction);
          m_prediction->publish(observation);
          trace.predicted = true;
        }
      return msg.detections.empty() ? "empty" : "no_geometry";
    }
    if (m_mount.State() == OASIS::LOCALIZATION::Registration::Confirmed)
    {
      observation.pose = OASIS::LOCALIZATION::Message(posterior);
      m_prediction->publish(observation);
      trace.predicted = true;
      return "confirmed";
    }
    m_previous = pose;
    trace.outcome = "pose_publish_error";
    observation.pose = OASIS::LOCALIZATION::Message(posterior);
    m_camera->publish(observation);
    ++m_publications;
    m_canPredict = true;
    return "published";
  }

  Scene m_scene;
  OASIS::LOCALIZATION::CameraMount m_mount;
  int64_t m_last{};
  uint64_t m_callbacks{}, m_publications{};
  bool m_canPredict = false;
  std::optional<cv::Affine3d> m_previous;
  rclcpp::Publisher<Camera>::SharedPtr m_camera, m_prediction;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_trace;
  rclcpp::Subscription<Tags>::SharedPtr m_tags;
};
} // namespace oasis_visualization
RCLCPP_COMPONENTS_REGISTER_NODE(oasis_visualization::HallwayRegistration)
