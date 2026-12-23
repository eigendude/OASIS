/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "optical_input.hpp"
#include "train/optical_trace.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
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

public:
  explicit TrainTracker(const rclcpp::NodeOptions& options)
    : Node("train_tracker", options),
      m_scene(SurveyPath()),
      m_map(StaticScene(m_scene)),
      m_registration(
          declare_parameter<std::vector<double>>("hallway_registration", std::vector<double>{})),
      m_filter(m_scene.Length(), m_registration)
  {
    const auto qos = rclcpp::SensorDataQoS();
    const auto file = std::filesystem::path(SurveyPath()).parent_path() / "side.pgm";
    const auto side = cv::imread(file.string(), cv::IMREAD_GRAYSCALE);
    const auto rear = cv::imread((file.parent_path() / "end.pgm").string(), cv::IMREAD_GRAYSCALE);
    if (rear.size() != cv::Size(15, 39))
      throw std::runtime_error("Missing Falcon end markings");
    if (side.size() != cv::Size(52, 26))
      throw std::runtime_error("Missing Station side panel");
    for (size_t i = 0; i < 4; i++)
      m_inputs[i] = std::make_unique<OpticalInput>(*this, m_scene, 1 << i, i == 2 ? rear : side);
    m_diagnostics = create_publisher<std_msgs::msg::String>("/oasis/boxcar/optical/evidence", 30);
    m_trace = create_publisher<std_msgs::msg::String>("/oasis/boxcar/optical/v2",
                                                      rclcpp::QoS(64).best_effort());
    m_status = create_publisher<std_msgs::msg::String>("/oasis/boxcar/optical/status", 5);
    m_observations = create_publisher<Estimate>("/oasis/boxcar/observation", 10);
    m_collect = create_wall_timer(5ms, [this] { Collect(); });
    m_camera = create_subscription<Camera>("/oasis/falcon/optical_pose", qos,
                                           [this](Camera::ConstSharedPtr c)
                                           { ObserveCamera(m_cameras, c); });
    m_hallway = create_subscription<Camera>("/oasis/hallway/optical_pose", qos,
                                            [this](Camera::ConstSharedPtr c)
                                            { ObserveCamera(m_hallwayHistory, c); });
    m_service = create_service<Query>(
        "/oasis/scene_at",
        [this](const std::shared_ptr<Query::Request> request,
               std::shared_ptr<Query::Response> reply)
        {
          *reply = m_map;
          reply->header.stamp = request->exposure.stamp;
          const double t = rclcpp::Time(reply->header.stamp).seconds();
          if (auto estimate = m_filter.At(rclcpp::Time(reply->header.stamp).nanoseconds()))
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
    return age >= -.05 && age <= 3.;
  }

  void ObserveCamera(History& history, const Camera::ConstSharedPtr& c)
  {
    if (c->header.frame_id != "world" || !Fresh(c->header))
      return;
    const auto& q = c->pose.pose.orientation;
    const double n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (!std::isfinite(n) || std::abs(n - 1) > .001 || !cv::checkRange(Transform(c->pose).matrix) ||
        !cv::checkRange(cv::Matx<double, 6, 6>(c->pose.covariance.data())))
      return;
    const auto stamp = rclcpp::Time(c->header.stamp);
    auto it =
        std::lower_bound(history.begin(), history.end(), stamp, [](const auto& a, const auto& t)
                         { return rclcpp::Time(a->header.stamp) < t; });
    if (it != history.end() && rclcpp::Time((*it)->header.stamp) == stamp)
      return;
    history.insert(it, c);
    if (&history == &m_cameras)
      m_inputs[2]->Pose(c);
    else
    {
      m_inputs[1]->Pose(c);
      m_inputs[3]->Pose(c);
    }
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

  void Trace(const std::string& text)
  {
    std_msgs::msg::String row;
    row.data =
        std::to_string(++m_sequence) + " " + std::to_string(now().nanoseconds()) + " " + text;
    m_trace->publish(row);
  }
  void Collect()
  {
    const auto current = now().nanoseconds();
    if (current < m_epoch)
    {
      m_filter = OpticalHistory(m_scene.Length(), m_registration);
      m_published = 0;
      if (m_trace->get_subscription_count())
        Trace("clock-reset");
      m_cameras.clear();
      m_hallwayHistory.clear();
      for (auto& input : m_inputs)
        input->Clear();
    }
    m_epoch = current;
    const bool tracing = m_trace->get_subscription_count() > 0;
    for (auto& input : m_inputs)
      for (const auto& row : input->Diagnostics(tracing))
        if (tracing)
          Trace(row);
    for (auto& input : m_inputs)
      for (const auto& e : input->Drain())
      {
        const auto rewind = std::max<int64_t>(0, m_filter.Latest() - e.ns);
        const bool stale = current - e.ns > 3000000000LL;
        const bool inserted = !stale && m_filter.Insert(e);
        const auto* result = inserted ? m_filter.Find(e.ns, e.source) : nullptr;
        if (tracing)
          Trace(TraceEvent(e,
                           stale                           ? "late"
                           : inserted                      ? "insert"
                           : m_filter.Find(e.ns, e.source) ? "duplicate"
                                                           : "invalid-or-cut",
                           rewind, result));
        if (!result)
          continue;
        if (result->selected >= 0 && result->selected < e.count)
        {
          const auto& p = e.peaks[result->selected];
          Estimate obs;
          obs.header.frame_id = "track";
          obs.header.stamp = rclcpp::Time(e.ns);
          obs.position_m = std::fmod(p.s + m_scene.Length(), m_scene.Length());
          obs.velocity_mps = result->flowStart ? e.speed : 0;
          obs.cameras = e.source;
          obs.covariance = {p.scale * p.scale + p.shared * p.shared, 0, 0,
                            result->flowStart ? e.speedScale * e.speedScale : -1.};
          m_observations->publish(obs);
        }
        if (m_diagnostics->get_subscription_count())
        {
          std::ostringstream out;
          out.precision(15);
          out << e.ns << ' ' << int(e.source) << ' ' << e.receipt << ' ' << e.decoded << ' '
              << e.done << ' ' << now().nanoseconds() << ' ' << e.count;
          for (auto& p : e.peaks)
            out << ' ' << p.s << ' ' << p.scale << ' ' << p.score << ' ' << p.shared << ' '
                << p.support;
          out << ' ' << e.from << ' ' << e.speed << ' ' << e.speedScale << ' ' << e.support << ' '
              << result->selected << ' ' << result->residual << ' ' << result->variance << ' '
              << result->depthNs << ' ' << result->occupancy << ' ' << result->flowStart << ' '
              << result->winding << ' ' << result->reason << ' ' << e.ready << ' ' << e.backlog
              << ' ' << result->adjustment << ' ' << result->sensitivity;
          std_msgs::msg::String row;
          row.data = out.str();
          m_diagnostics->publish(row);
        }
      }
  }
  void Publish()
  {
    const auto stamp = now();
    const auto ns = stamp.nanoseconds();
    if (ns <= m_published)
      return;
    m_published = ns;
    const char* decision{};
    const auto state = m_filter.At(ns, &decision);
    if (m_trace->get_subscription_count())
    {
      std::ostringstream row;
      row << std::setprecision(17) << "query " << ns << ' ' << decision;
      TraceState(row, state);
      Trace(row.str());
    }
    std_msgs::msg::String status;
    std::ostringstream out;
    out << ns << ' '
        << (state ? (ns - state->observedNs <= 100000000 ? "recent" : "predicted") : "lost") << ' '
        << (state ? state->observedNs : 0) << ' ' << (state ? int(state->views) : 0);
    status.data = out.str();
    m_status->publish(status);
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
  const std::vector<double> m_registration;
  OpticalHistory m_filter;
  std::array<std::unique_ptr<OpticalInput>, 4> m_inputs;
  int64_t m_published{}, m_epoch{};
  uint64_t m_sequence{};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_trace;
  rclcpp::TimerBase::SharedPtr m_collect;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_diagnostics, m_status;
  rclcpp::Publisher<Estimate>::SharedPtr m_observations;
  History m_cameras, m_hallwayHistory;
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
