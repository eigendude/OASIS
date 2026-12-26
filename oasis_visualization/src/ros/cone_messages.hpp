/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "cones/cones.hpp"
#include "ros/landmarks.hpp"

#include <oasis_msgs/msg/traffic_cone_array.hpp>
#include <rclcpp/time.hpp>

namespace OASIS::CONES
{
using Cone = oasis_msgs::msg::TrafficCone;

inline Cone Encode(const Fix& fix, bool neural = false)
{
  Cone c;
  c.id = fix.id;
  c.base_m.x = fix.position[0];
  c.base_m.y = fix.position[1];
  c.base_m.z = fix.position[2];
  c.height_m = HEIGHT;
  c.tabletop = fix.views.size() == 1;
  c.unresolved = {
      "association",    "lens", "footprint bias", "nominal height", "cross-camera calibration",
      "clock alignment"};
  if (fix.competition != Competition::None)
    c.unresolved.emplace_back("multiple compatible camera matches");
  if (fix.competition == Competition::NearTie)
    c.unresolved.emplace_back("near-tied camera matches");
  if (c.tabletop)
    c.unresolved.emplace_back("support elevation");
  std::copy_n(fix.covariance.val, 9, c.covariance.begin());
  std::copy_n(fix.pixel.val, 9, c.pixel_covariance.begin());
  std::copy_n(fix.support.val, 3, c.support_jacobian.begin());
  for (const auto& v : fix.views)
  {
    auto& o = c.observations.emplace_back();
    o.camera = v.source.camera;
    o.header.frame_id = v.source.frame;
    o.header.stamp = rclcpp::Time(v.source.ns);
    o.camera_in_t0 = LOCALIZATION::Message({v.source.pose, v.source.covariance});
    std::copy_n(v.source.k.val, 9, o.k.begin());
    o.u_px = v.base.x;
    o.v_px = v.base.y;
    o.height_px = v.height;
    o.score = v.score;
    if (!neural && v.score <= 1)
      c.unresolved.emplace_back(v.source.camera + " template association");
    std::copy_n(v.noise.val, 4, o.pixel_covariance.begin());
    std::copy_n(v.poseJacobian.val, 18, o.pose_jacobian.begin());
    std::copy_n(v.pixelJacobian.val, 6, o.pixel_jacobian.begin());
  }
  return c;
}

inline std::optional<Observation> Read(const oasis_msgs::msg::ConeObservation& o)
{
  const auto pose = LOCALIZATION::ReadPose(o.camera_in_t0.pose);
  if (!pose || !o.distortion.empty() || o.header.stamp.sec < 0 ||
      o.header.stamp.nanosec >= 1000000000)
    return {};
  Observation v;
  v.source = {o.camera,
              o.header.frame_id,
              rclcpp::Time(o.header.stamp).nanoseconds(),
              *pose,
              Covariance(o.camera_in_t0.covariance.data()),
              cv::Matx33d(o.k.data())};
  v.height = o.height_px;
  v.score = o.score;
  v.base = {o.u_px, o.v_px};
  v.noise = cv::Matx22d(o.pixel_covariance.data());
  v.poseJacobian = cv::Matx<double, 3, 6>(o.pose_jacobian.data());
  v.pixelJacobian = cv::Matx<double, 3, 2>(o.pixel_jacobian.data());
  if (!Valid(v.source) || !(v.base.x >= 0 && v.base.x < 1920 && v.base.y >= 0 && v.base.y < 1080))
    return {};
  return v;
}
} // namespace OASIS::CONES
