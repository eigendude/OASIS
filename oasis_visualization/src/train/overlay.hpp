/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "messages.hpp"

#include <array>
#include <optional>

#include <apriltag_msgs/msg/april_tag_detection_array.hpp>

namespace OASIS::TRAIN
{
using Quad = std::array<cv::Point2d, 4>;

// Per-view appearance residuals. The boxcar dynamics live only on MegaPegasus.
class Overlay
{
public:
  explicit Overlay(bool hallway) : m_scene(SurveyPath()), m_hallway(hallway) {}
  void Draw(cv::Mat& pixels,
            const Query::Response* scene,
            const apriltag_msgs::msg::AprilTagDetectionArray* detections,
            double time);

private:
  struct Landmark
  {
    bool visible{};
    Quad last{}; // Measured corners on the rectified grid
    Quad bias{}; // Survey projection residuals in pixels
    double variance{4.};
  };
  void Mesh(cv::Mat& pixels, const cv::Affine3d& optical, const cv::Matx33d& k);
  Scene m_scene;
  bool m_hallway;
  std::array<Landmark, 10> m_landmarks{};
  double m_time{};
};
} // namespace OASIS::TRAIN
