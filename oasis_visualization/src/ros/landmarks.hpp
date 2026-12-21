/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "localization/camera.hpp"
#include "train/messages.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <span>
#include <stdexcept>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <oasis_msgs/msg/april_tag_map.hpp>
#include <opencv2/core/quaternion.hpp>
#include <rclcpp/qos.hpp>

namespace OASIS::LOCALIZATION
{
using Map = oasis_msgs::msg::AprilTagMap;
using DeskMap = geometry_msgs::msg::PoseArray;
using DeskPoses = std::array<cv::Affine3d, 3>;
using Stamped = geometry_msgs::msg::PoseWithCovarianceStamped;

inline rclcpp::QoS MapQuality()
{
  return rclcpp::QoS(1).reliable().transient_local();
}

// J1 tabletop centers in metres and Rodrigues vectors in radians, from
// Station towards the far turn. The top is two brick heights below J1.
// Fit X and yaw to the four girder ends on each run. Retain the camera
// survey's transverse centers except at the far turn, where the back
// guard needs 48 mm of desktop behind the rail centerline.
inline constexpr std::array<double, 18> DESK_SURVEY{-.0009, .198, -.0192, 0., 0., .0104,
                                                    1.7915, .194, -.0192, 0., 0., .0025,
                                                    3.5841, .305, -.0192, 0., 0., -.0054};

inline bool ValidDesks(std::span<const double> values)
{
  return values.size() == DESK_SURVEY.size() &&
         std::all_of(values.begin(), values.end(), [](double d) { return std::isfinite(d); });
}

inline DeskMap DeskLandmarks(std::span<const double> values)
{
  if (!ValidDesks(values))
    throw std::invalid_argument("Expected three finite desk poses");
  DeskMap map;
  map.header.frame_id = "J1";
  while (!values.empty())
  {
    const cv::Affine3d pose(cv::Vec3d(values.data() + 3), cv::Vec3d(values.data()));
    map.poses.push_back(TRAIN::Distribution(pose, cv::Matx33d::zeros(), 0).pose);
    values = values.subspan(6);
  }
  return map;
}

inline std::optional<cv::Affine3d> ReadPose(const geometry_msgs::msg::Pose& pose)
{
  const auto& p = pose.position;
  const auto& o = pose.orientation;
  const cv::Quatd q(o.w, o.x, o.y, o.z);
  // Accept unit quaternions to within one part per million
  if (!(std::abs(q.norm() - 1.) < 1e-6))
    return {};
  cv::Affine3d result(q.toRotMat3x3(), cv::Vec3d(p.x, p.y, p.z));
  if (!cv::checkRange(result.matrix))
    return {};
  return result;
}

// The landmark publisher replaces all ten tag36h11 poses in one revision
using TagPoses = std::array<cv::Affine3d, 10>;

inline std::optional<TagPoses> ReadTags(const Map& map)
{
  if (map.header.frame_id != "J1")
    return {};
  TagPoses result;
  std::array<bool, 10> seen{};
  for (const auto& entry : map.entries)
  {
    const auto id = static_cast<size_t>(entry.id);
    if (!entry.initialized || entry.family != "tag36h11" || id >= result.size())
      continue;
    const auto pose = ReadPose(entry.pose.pose);
    if (!pose || seen[id])
      return {};
    result[id] = *pose;
    seen[id] = true;
  }
  if (std::find(seen.begin(), seen.end(), false) != seen.end())
    return {};
  return result;
}

inline std::optional<DeskPoses> ReadDesks(const DeskMap& map)
{
  DeskPoses result;
  if (map.header.frame_id != "J1" || map.poses.size() != result.size())
    return {};
  for (size_t i = 0; i < result.size(); ++i)
  {
    const auto pose = ReadPose(map.poses[i]);
    if (!pose)
      return {};
    result[i] = *pose;
  }
  return result;
}

inline TRAIN::Pose Message(const Estimate& e)
{
  auto out = TRAIN::Distribution(e.pose, cv::Matx33d::zeros(), 0);
  std::copy_n(e.covariance.val, 36, out.covariance.begin());
  return out;
}

inline Cov Axes(const cv::Matx33d& rotation)
{
  Cov out = Cov::zeros();
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      out(i, j) = out(i + 3, j + 3) = rotation(i, j);
  return out;
}

inline Estimate Read(const TRAIN::Pose& pose)
{
  return {TRAIN::Transform(pose), Cov(pose.covariance.data())};
}
} // namespace OASIS::LOCALIZATION
