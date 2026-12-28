/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "train/camera_guide.hpp"

#include <sensor_msgs/msg/camera_info.hpp>

namespace OASIS::TRAIN
{
// The HD relay preserves the raw sensor grid and its rectification
inline bool NativeHD(const sensor_msgs::msg::CameraInfo& info)
{
  return info.width == 1920 && info.height == 1080 && info.binning_x <= 1 && info.binning_y <= 1 &&
         !info.roi.x_offset && !info.roi.y_offset &&
         (!info.roi.width || info.roi.width == info.width) &&
         (!info.roi.height || info.roi.height == info.height) &&
         cv::checkRange(cv::Matx33d(info.k.data())) && info.k[0] > 0 && info.k[4] > 0;
}

inline std::optional<FisheyeLens> ReadFalconLens(const sensor_msgs::msg::CameraInfo& info)
{
  if (NativeHD(info) && info.header.frame_id == "camera_link" &&
      info.distortion_model == "equidistant" && info.d.size() == 4 && cv::checkRange(info.d))
    return FisheyeLens{cv::Matx33d(info.k.data()), cv::Vec4d(info.d.data()),
                       cv::Matx33d(info.r.data())};
  return {};
}

inline std::optional<PlumbBob> ReadHallwayDistortion(const sensor_msgs::msg::CameraInfo& info)
{
  if (NativeHD(info) && info.header.frame_id == "kinect2_rgb_optical_frame" &&
      info.distortion_model == "plumb_bob" && info.d.size() == 5 && cv::checkRange(info.d))
    return PlumbBob(info.d.data());
  return {};
}

inline std::optional<Lens> ReadLaptopLens(const sensor_msgs::msg::CameraInfo& info, bool satellite)
{
  const auto frame = satellite ? "satellite_camera_optical_frame" : "desk_camera_optical_frame";
  if (info.header.frame_id != frame || info.width != (satellite ? 1280u : 1920u) ||
      info.height != (satellite ? 720u : 1080u) || info.binning_x > 1 || info.binning_y > 1 ||
      info.roi.x_offset || info.roi.y_offset || (info.roi.width && info.roi.width != info.width) ||
      (info.roi.height && info.roi.height != info.height) || info.distortion_model != "plumb_bob" ||
      info.d.size() != 5)
    return {};
  const Lens lens{cv::Matx33d(info.k.data()), PlumbBob(info.d.data())};
  if (!cv::checkRange(lens.k) || !cv::checkRange(lens.d) || lens.k(0, 0) <= 0 ||
      lens.k(1, 1) <= 0 || lens.k(2, 2) != 1.)
    return {};
  return lens;
}

inline std::optional<Lens> ReadDeskLens(const sensor_msgs::msg::CameraInfo& info)
{
  return ReadLaptopLens(info, false);
}
} // namespace OASIS::TRAIN
