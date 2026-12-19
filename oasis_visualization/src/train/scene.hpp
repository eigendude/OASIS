/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <string>

#include <opencv2/core.hpp>
#include <opencv2/core/affine.hpp>

namespace OASIS::TRAIN
{
// Signed shortest distance from b to a on a closed loop, in metres
double Delta(double a, double b, double length);

// Fixed track, landmarks and body mesh. All coordinates are in metres.
class Scene
{
public:
  explicit Scene(const std::string& file);
  double Length() const;
  cv::Vec3d Point(double s) const;
  cv::Affine3d Pose(double s) const;
  cv::Matx33d Covariance(double s, bool inWorld) const;

  cv::Affine3d world; // WORLD from J1
  cv::Affine3d hallway; // Rectified Hallway optical frame from J1
  cv::Affine3d board, station; // Fixed checkerboard and Station in WORLD
  cv::Matx33d hallwayK, falconK;
  cv::Mat tags, tagCov; // Four XYZ corners per ID and joint center covariance
  cv::Mat faces, vertices; // Vertex count and BGR per face, followed by XYZ rows
private:
  int Segment(double& s) const;
  cv::Mat m_rails, m_worldCov, m_localCov;
};
} // namespace OASIS::TRAIN
