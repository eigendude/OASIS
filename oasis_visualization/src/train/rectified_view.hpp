/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "pose/pose_overlay.hpp"
#include "rails.hpp"

namespace OASIS::TRAIN
{
// Map native detections and optical poses to the full rectifier's pixel
// centres. The image itself is already rectified by ImageRectifier.
class RectifiedView
{
public:
  RectifiedView(cv::Size size,
                const Lens& native,
                const cv::Matx33d& rotation,
                const cv::Matx33d& full);
  bool Matches(cv::Size size,
               const Lens& native,
               const cv::Matx33d& rotation,
               const cv::Matx33d& full) const;
  const Lens& Projection() const { return m_projection; }
  cv::Affine3d FromWorld(const cv::Affine3d& optical) const;
  void Rectify(cv::InputOutputArray pixels) const;
  void DrawPose(cv::Mat& image, const POSE::Person& person) const;
  void ClearPadding(cv::Mat& image) const;

private:
  cv::Size m_size;
  Lens m_native;
  cv::Matx33d m_rotation;
  Lens m_projection;
  bool m_identity;
  cv::Mat m_padding;
};
} // namespace OASIS::TRAIN
