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
// Support plane under J1, parallel to the joint axes
inline constexpr char BASE_FRAME[] = "J1_base";

// Signed shortest distance from b to a on a closed loop, in metres
double Delta(double a, double b, double length);

// Fixed track, landmarks and body mesh. All coordinates are in metres.
class Scene
{
public:
  explicit Scene(const std::string& file);
  double Length() const;
  // Survey rows include the closing repeat of the first joint
  int JointCount() const { return m_rails.rows; }
  double Distance(int joint) const { return m_rails.at<double>(joint, 0); }
  // Plan tangent in the J1 plane per metre of route distance
  cv::Vec3d Tangent(int joint) const
  {
    const auto* row = m_rails.ptr<double>(joint);
    return {row[4], row[5], 0};
  }
  cv::Vec3d Point(double s) const;
  cv::Affine3d Pose(double s) const;
  cv::Matx33d Covariance(double s, bool inWorld) const;

  cv::Affine3d world; // J1_base from J1, one brick along +Z
  cv::Matx33d surveyAxes; // Rotate archived survey uncertainties into J1 axes
  cv::Affine3d hallway; // Rectified Hallway optical frame from J1
  cv::Affine3d board, station; // Surveyed print and nominal camera in J1_base
  cv::Affine3d hallwayBoard; // Board in J1_base tied to the Hallway tag registration
  cv::Affine3d stationFromBoard; // Initial optical seed for a partial print
  cv::Matx33d hallwayK, falconK, stationK;
  cv::Mat stationD;
  cv::Mat tags, tagCov; // Four XYZ corners per ID and joint center covariance
  cv::Mat hallwayTags; // J1_base corners tied to the Hallway rail survey
  cv::Mat faces, vertices; // Vertex count and BGR per face, followed by XYZ rows
private:
  int Segment(double& s) const;
  cv::Mat m_rails, m_worldCov, m_localCov;
};
} // namespace OASIS::TRAIN
