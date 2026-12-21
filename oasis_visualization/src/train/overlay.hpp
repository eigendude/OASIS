/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "messages.hpp"
#include "rails.hpp"
#include "registration.hpp"

#include <array>
#include <optional>

#include <apriltag_msgs/msg/april_tag_detection_array.hpp>

namespace OASIS::TRAIN
{
// Recover conservative optical depth in mm from an unmarked BGR8 Kinect
// frame if the registered metric packet for this exposure did not arrive.
cv::Mat DepthFromViridis(const cv::Mat& bgr);

// Per-view appearance residuals. The boxcar dynamics live only on MegaPegasus.
class Overlay
{
public:
  enum class View
  {
    Falcon,
    Hallway,
    Station
  };
  explicit Overlay(View view) : m_scene(SurveyPath()), m_rails(m_scene), m_view(view) {}
  void Draw(cv::Mat& pixels,
            const Query::Response* scene,
            const apriltag_msgs::msg::AprilTagDetectionArray* detections,
            double time,
            const std::vector<cv::Point2f>& board = {},
            const cv::Mat& depthMm = {});

private:
  struct Landmark
  {
    bool visible{};
    Quad last{}; // Measured corners on the rectified grid
    Quad bias{}; // Survey projection residuals in pixels
    double variance{4.};
  };
  void Mesh(cv::Mat& pixels,
            const cv::Affine3d& optical,
            const Lens& lens,
            const cv::Mat& depthMm = {});
  Scene m_scene;
  Rails m_rails;
  View m_view;
  std::array<Landmark, 10> m_landmarks{};
  double m_time{};
};
} // namespace OASIS::TRAIN
