/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/messages.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <oasis_msgs/msg/conductor_state.hpp>
#include <oasis_msgs/msg/power_meter.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace oasis_visualization
{
using namespace OASIS::TRAIN;
using namespace std::chrono_literals;

class TrainTracker final : public rclcpp::Node
{
  using Camera = geometry_msgs::msg::PoseWithCovarianceStamped;
  using History = std::deque<Camera::ConstSharedPtr>;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
  using Twist = geometry_msgs::msg::TwistWithCovarianceStamped;
  using Imu = sensor_msgs::msg::Imu;
  using TF = tf2_msgs::msg::TFMessage;
  using Meter = oasis_msgs::msg::PowerMeter;
  using Control = oasis_msgs::msg::ConductorState;

public:
  explicit TrainTracker(const rclcpp::NodeOptions& options)
    : Node("train_tracker", options),
      m_scene(SurveyPath()),
      m_map(StaticScene(m_scene)),
      m_filter(m_scene.Length())
  {
    const auto qos = rclcpp::SensorDataQoS();
    m_fixes = create_subscription<Estimate>(
        "/oasis/boxcar/observation", qos,
        [this](const Estimate& f)
        {
          if (f.header.frame_id != "track" || !Fresh(f.header) || !std::isfinite(f.offset_u_px) ||
              !std::isfinite(f.offset_v_px) || std::abs(f.offset_u_px) > 20 ||
              std::abs(f.offset_v_px) > 20)
            return;
          State sample;
          const auto exposure = rclcpp::Time(f.header.stamp);
          sample.time = exposure.seconds();
          sample.observedNs = exposure.nanoseconds();
          sample.mean = {f.position_m, f.velocity_mps};
          sample.cov = cv::Matx22d(f.covariance.data());
          sample.views = f.cameras;
          sample.offset = {f.offset_u_px, f.offset_v_px};
          m_filter.Correct(sample);
        });
    m_camera = create_subscription<Camera>("/oasis/falcon/optical_pose", qos,
                                           [this](Camera::ConstSharedPtr c)
                                           { ObserveCamera(m_cameras, c); });
    m_hallway = create_subscription<Camera>("/oasis/hallway/optical_pose", qos,
                                            [this](Camera::ConstSharedPtr c)
                                            { ObserveCamera(m_hallwayHistory, c); });
    for (size_t i = 0; i < 2; ++i)
    {
      m_power[i] = create_subscription<Meter>(
          "/oasis/station/power/power_meter_" + std::to_string(i), qos,
          [this, i](Meter::ConstSharedPtr meter) { m_meters[i] = meter; });
    }
    m_controls = create_subscription<Control>(
        "/oasis/station/conductor_state", qos,
        [this](const Control& c)
        {
          if (!Fresh(c.header))
            return;
          Drive d;
          d.time = rclcpp::Time(c.header.stamp).seconds();
          d.duty = c.duty_cycle;
          d.supply = c.supply_voltage;
          d.volts = c.motor_voltage;
          d.meters = true;
          for (const auto& meter : m_meters)
          {
            if (!meter || meter->status != Meter::STATUS_OK || meter->overcurrent ||
                std::abs(d.time - rclcpp::Time(meter->header.stamp).seconds()) > .25 ||
                !std::isfinite(meter->current) || !std::isfinite(meter->power))
            {
              d.meters = false;
              break;
            }
            d.amps += std::abs(meter->current);
            d.watts += std::abs(meter->power);
          }
          if (!d.meters)
          {
            d.amps = c.motor_current;
            d.watts = d.amps * d.volts;
          }
          m_filter.Input(d);
        });
    m_service = create_service<Query>(
        "/oasis/scene_at",
        [this](const std::shared_ptr<Query::Request> request,
               std::shared_ptr<Query::Response> reply)
        {
          *reply = m_map;
          reply->header.stamp = request->exposure.stamp;
          const double t = rclcpp::Time(reply->header.stamp).seconds();
          if (auto estimate = m_filter.At(t))
            SetCar(*reply, m_scene, *estimate);
          reply->falcon_valid = CameraAt(m_cameras, t, reply->falcon, reply->falcon_observation);
          reply->hallway_valid =
              CameraAt(m_hallwayHistory, t, reply->hallway, reply->hallway_observation);
        });
    m_world = create_publisher<PoseStamped>("/oasis/boxcar/pose", 3);
    m_local = create_publisher<Camera>("/oasis/boxcar/j1/pose", 3);
    m_imu = create_publisher<Imu>("/oasis/boxcar/ahrs/imu", 3);
    m_velocity = create_publisher<Twist>("/oasis/boxcar/ahrs/forward_twist", 3);
    m_track = create_publisher<Estimate>("/oasis/boxcar/track", 3);
    m_tf = create_publisher<TF>("/tf", 10);
    m_static = create_publisher<TF>("/tf_static", rclcpp::QoS(1).transient_local().reliable());
    TF fixed;
    auto& j1 = fixed.transforms.emplace_back();
    j1.header = m_map.header;
    j1.header.stamp = now();
    j1.child_frame_id = "J1";
    j1.transform.translation.x = m_map.j1.pose.position.x;
    j1.transform.translation.y = m_map.j1.pose.position.y;
    j1.transform.translation.z = m_map.j1.pose.position.z;
    j1.transform.rotation = m_map.j1.pose.orientation;
    m_static->publish(fixed);
    // Send the 79 joint distributions once, including to late subscribers
    m_survey = create_publisher<Survey>("/oasis/track/survey",
                                        rclcpp::QoS(1).transient_local().reliable());
    auto survey = RailSurvey(m_scene);
    survey.header.stamp = j1.header.stamp;
    m_survey->publish(survey);
    m_clock = create_wall_timer(33ms, [this] { Publish(); });
  }

private:
  bool Fresh(const std_msgs::msg::Header& header)
  {
    const double age = now().seconds() - rclcpp::Time(header.stamp).seconds();
    return age >= -.05 && age <= .75;
  }

  void ObserveCamera(History& history, const Camera::ConstSharedPtr& c)
  {
    if (c->header.frame_id != "world" || !Fresh(c->header))
      return;
    const auto stamp = rclcpp::Time(c->header.stamp);
    if (!history.empty() && stamp <= rclcpp::Time(history.back()->header.stamp))
      return;
    history.push_back(c);
    // Retain eight seconds at the maximum supported 30 Hz camera rate
    while (history.size() > 256 ||
           stamp.seconds() - rclcpp::Time(history.front()->header.stamp).seconds() > 8)
      history.pop_front();
  }

  bool CameraAt(const History& history,
                double t,
                Pose& pose,
                std_msgs::msg::Header& observation) const
  {
    // Interpolate a bracketed mobile camera on SO(3). Outside a bracket
    // retain its last pose briefly with increasing uncertainty.
    auto next = std::upper_bound(history.begin(), history.end(), t, [](double a, const auto& b)
                                 { return a < rclcpp::Time(b->header.stamp).seconds(); });
    if (next == history.begin())
      return false;
    const auto& a = **std::prev(next);
    const double dt = t - rclcpp::Time(a.header.stamp).seconds();
    if (dt > .75)
      return false;
    observation = a.header;
    pose = a.pose;
    double age = dt;
    if (dt > 0 && next != history.end())
    {
      const auto& b = **next;
      const double gap =
          rclcpp::Time(b.header.stamp).seconds() - rclcpp::Time(a.header.stamp).seconds();
      if (gap > 0 && gap < .3)
      {
        const double u = dt / gap;
        const auto from = Transform(a.pose);
        const auto to = Transform(b.pose);
        const auto omega = cv::Affine3d(from.rotation().t() * to.rotation()).rvec();
        const cv::Affine3d result(from.rotation() * cv::Affine3d(omega * u).rotation(),
                                  from.translation() * (1 - u) + to.translation() * u);
        pose.pose = Distribution(result, cv::Matx33d::zeros(), 0).pose;
        age = std::min(dt, gap - dt);
      }
    }
    for (size_t i = 0; i < 6; ++i)
      pose.covariance[7 * i] += std::pow(age * (i < 3 ? .20 : .35), 2);
    return true;
  }

  void Publish()
  {
    const auto stamp = now();
    const auto state = m_filter.At(stamp.seconds());
    if (!state)
      return;
    Query::Response output;
    output.header.stamp = stamp;
    output.header.frame_id = "world";
    SetCar(output, m_scene, *state);
    PoseStamped world;
    world.header = output.header;
    world.pose = output.boxcar.pose;
    Camera local;
    local.header = world.header;
    local.header.frame_id = "J1";
    local.pose = output.boxcar_j1;
    Imu imu;
    imu.header = local.header;
    // Kodi expects the sensor body name here. The quaternion is the
    // orientation of that body in J1, as in the explicit J1 pose.
    imu.header.frame_id = "base_link";
    imu.orientation = local.pose.pose.orientation;
    for (size_t r = 0; r < 3; ++r)
      for (size_t c = 0; c < 3; ++c)
        imu.orientation_covariance[3 * r + c] = local.pose.covariance[6 * (r + 3) + c + 3];
    imu.angular_velocity_covariance[0] = -1;
    imu.linear_acceleration_covariance[0] = -1;
    Twist twist;
    twist.header = world.header;
    twist.header.frame_id = "base_link";
    twist.twist.twist.linear.x = state->mean[1];
    twist.twist.covariance[0] = state->cov(1, 1);
    for (int i = 1; i < 6; ++i)
      twist.twist.covariance[i * 7] = 1e6;
    TF tf;
    auto& body = tf.transforms.emplace_back();
    body.header = world.header;
    body.child_frame_id = "boxcar/base_link";
    body.transform.translation.x = world.pose.position.x;
    body.transform.translation.y = world.pose.position.y;
    body.transform.translation.z = world.pose.position.z;
    body.transform.rotation = world.pose.orientation;
    m_tf->publish(tf);
    m_world->publish(world);
    m_local->publish(local);
    m_imu->publish(imu);
    m_velocity->publish(twist);
    m_track->publish(output.track);
  }
  Scene m_scene;
  Query::Response m_map;
  Tracker m_filter;
  History m_cameras, m_hallwayHistory;
  std::array<Meter::ConstSharedPtr, 2> m_meters;
  std::array<rclcpp::Subscription<Meter>::SharedPtr, 2> m_power;
  rclcpp::Subscription<Control>::SharedPtr m_controls;
  rclcpp::Subscription<Estimate>::SharedPtr m_fixes;
  rclcpp::Subscription<Camera>::SharedPtr m_camera, m_hallway;
  rclcpp::Service<Query>::SharedPtr m_service;
  rclcpp::Publisher<PoseStamped>::SharedPtr m_world;
  rclcpp::Publisher<Camera>::SharedPtr m_local;
  rclcpp::Publisher<Imu>::SharedPtr m_imu;
  rclcpp::Publisher<Twist>::SharedPtr m_velocity;
  rclcpp::Publisher<Estimate>::SharedPtr m_track;
  rclcpp::Publisher<TF>::SharedPtr m_tf, m_static;
  rclcpp::Publisher<Survey>::SharedPtr m_survey;
  rclcpp::TimerBase::SharedPtr m_clock;
};
} // namespace oasis_visualization
RCLCPP_COMPONENTS_REGISTER_NODE(oasis_visualization::TrainTracker)
