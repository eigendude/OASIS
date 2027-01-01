/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "landmarks.hpp"
#include "registration_trace.hpp"
#include "train/hallway_view.hpp"

#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace OASIS::TRAIN
{
// Only the annotator owns this state. Join optical poses to the original
// arrays by exposure before considering a fallback for a depth frame.
class HallwayDisplay
{
  using Imu = sensor_msgs::msg::Imu;
  using Tags = apriltag_msgs::msg::AprilTagDetectionArray;
  using History = std::deque<LOCALIZATION::Stamped::ConstSharedPtr>;

  static int64_t Stamp(const auto& message) { return Stamp(message.header); }
  static int64_t Stamp(const std_msgs::msg::Header& header)
  {
    const auto& t = header.stamp;
    return int64_t(t.sec) * 1'000'000'000 + t.nanosec;
  }

public:
  void Add(Imu::ConstSharedPtr msg) { Queue(m_force, std::move(msg)); }
  void Add(Tags::ConstSharedPtr msg) { Queue(m_tags, std::move(msg)); }

  // Update this draw's private reply only. Return true on a discontinuity
  // so an active orbit cannot keep drawing its old launch transform.
  bool Apply(const Scene& scene,
             const std_msgs::msg::Header& image,
             const History& cameras,
             Query::Response::SharedPtr& reply)
  {
    if (image.frame_id != FRAME)
      return false;
    const int64_t ns = Stamp(image);
    if (ns < m_last)
      *this = {};
    m_last = ns;
    const auto before = m_rejected;
    while (!m_tags.empty() && Stamp(*m_tags.front()) <= ns)
    {
      const auto& msg = *m_tags.front();
      const auto t = Stamp(msg);
      Accelerations(t);
      RegistrationTrace trace(msg, 0, 0, 0);
      const auto corners = trace.Select(scene);
      if (msg.header.frame_id != FRAME || !trace.ValidStamp() ||
          ((trace.duplicate || trace.screen) &&
           std::count_if(corners.begin(), corners.end(), [](const auto& c) { return bool(c); }) <
               2))
        m_view.Cancel(t);
      else
      {
        std::optional<LOCALIZATION::Estimate> measured;
        for (const auto& camera : cameras)
          if (camera->header.stamp == msg.header.stamp &&
              LOCALIZATION::ReadPose(camera->pose.pose) &&
              ValidCovariance(LOCALIZATION::Cov(camera->pose.covariance.data())))
          {
            measured = LOCALIZATION::Read(camera->pose);
            break;
          }
        m_view.Observe(scene, t, corners, measured);
      }
      m_tags.pop_front();
    }
    Accelerations(ns);
    const auto sample = m_view.At(ns);
    m_rejected = m_view.RejectedThrough();
    if (reply && reply->hallway_valid && m_rejected &&
        Stamp(reply->hallway_observation) <= m_rejected)
      reply->hallway_valid = false;
    // SceneAt may lack a pair already resolved here. Depth and RGB have
    // different exposure times, so cover the first depth frame too.
    // Preserve a fresh interpolated scene and every newer observation.
    if (sample &&
        (!reply || ns == sample->source || ns - sample->source > LOCAL_AGE ||
         (sample->stationary && !reply->hallway_valid)) &&
        (!reply || !reply->hallway_valid || Stamp(reply->hallway_observation) <= sample->source))
    {
      if (!reply)
      {
        reply = std::make_shared<Query::Response>();
        reply->header = image;
        reply->header.frame_id = BASE_FRAME;
      }
      reply->hallway_valid = true;
      reply->hallway = LOCALIZATION::Message(sample->camera);
      reply->hallway_observation.frame_id = BASE_FRAME;
      reply->hallway_observation.stamp = rclcpp::Time(sample->source);
    }
    return m_rejected != before;
  }

private:
  static constexpr auto FRAME = "kinect2_rgb_optical_frame";
  // Preserve the ordinary two-frame optical deadline for a fresh pair
  static constexpr int64_t LOCAL_AGE = 135'000'000;

  template<typename Pointer>
  void Queue(std::deque<Pointer>& queue, Pointer msg)
  {
    // One second at 15 Hz plus a spare entry. Never skip unseen motion.
    if (queue.size() >= 16 || (!queue.empty() && Stamp(*msg) <= Stamp(*queue.back())))
    {
      m_view.Cancel(Stamp(*msg));
      queue.clear();
    }
    queue.push_back(std::move(msg));
  }

  void Accelerations(int64_t ns)
  {
    while (!m_force.empty() && Stamp(*m_force.front()) <= ns)
    {
      const auto& sample = *m_force.front();
      const auto& a = sample.linear_acceleration;
      const bool valid =
          sample.header.frame_id == FRAME && sample.header.stamp.nanosec < 1'000'000'000;
      m_view.Force(Stamp(sample), {a.x, a.y, a.z},
                   valid ? cv::Matx33d(sample.linear_acceleration_covariance.data())
                         : cv::Matx33d{});
      m_force.pop_front();
    }
  }

  HallwayView m_view;
  int64_t m_last{}, m_rejected{};
  std::deque<Imu::ConstSharedPtr> m_force;
  std::deque<Tags::ConstSharedPtr> m_tags;
};
} // namespace OASIS::TRAIN
