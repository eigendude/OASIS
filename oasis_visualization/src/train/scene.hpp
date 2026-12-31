/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/core/affine.hpp>

namespace OASIS::TRAIN
{
// Tabletop at the wall opposite the original J0 along the first straight
inline constexpr char BASE_FRAME[] = "T0";

// Nominal construction dimensions in metres
inline constexpr double PLATE_HEIGHT = .0032;
inline constexpr double BRICK_HEIGHT = .0096;
inline constexpr double SLEEPER_THICKNESS = PLATE_HEIGHT;
inline constexpr double RAIL_HEIGHT = 2 * PLATE_HEIGHT;
inline constexpr double RUNNING_HEIGHT = SLEEPER_THICKNESS + RAIL_HEIGHT;

// T0 from the historical level J1 grid, in metres. Only for archive readers.
inline cv::Affine3d FromLegacyJ1()
{
  return cv::Affine3d(cv::Matx33d::eye(), cv::Vec3d(.128, .180, .0192));
}

// Signed shortest distance from b to a on a closed loop, in metres
double Delta(double a, double b, double length);

// Dense storage order is independent of the detector's (family, ID) key.
struct PrintInfo
{
  std::string family;
  int id{};
  std::string surface;
  double size{};
  bool reference{};
  bool valid{};
  bool television{};
  bool curled{};
  double u{}, v{}, standoff{}, angle{};
};
inline std::string Family(const std::string& name)
{
  return !name.empty() && name.front() >= '0' && name.front() <= '9' ? "tag" + name : name;
}

// Fixed track, landmarks and body mesh. All coordinates are in metres.
class Scene
{
public:
  explicit Scene(const std::string& file);
  double Length() const;
  // Survey rows include the closing repeat of the first joint
  int JointCount() const { return m_rails.rows; }
  double Distance(int joint) const { return m_rails.at<double>(joint, 0); }
  // Plan tangent in the T0 plane per metre of route distance
  cv::Vec3d PlanDerivative(int joint) const
  {
    const auto* row = m_rails.ptr<double>(joint);
    return {row[4], row[5], 0};
  }
  // T0 from the outgoing rigid mounting surface at its start.
  cv::Affine3d Joint(int index) const;
  // End frame of the previous piece, at the same underside center.
  cv::Affine3d Incoming(int index) const;
  // Nearest point on both adjoining nominal rail-top planes.
  cv::Vec3d RunningSurface(int index) const;
  cv::Affine3d Projection(int index) const;
  // T0 from Tn. T0 is at the wall, distinct from Projection(0).
  cv::Affine3d Tabletop(int index) const;
  // Linear interpolation of roll about the running direction, in radians
  double Bank(double s) const;
  // Registered wheel path, including measured corrections at seams
  cv::Vec3d Contact(double s) const;
  // Vehicle axes from the rear and front contacts, independent of Jn axes
  cv::Affine3d Pose(double s) const;
  cv::Matx33d Covariance(double s, bool inWorld) const;

  cv::Affine3d fromPrint; // T0 from archived print survey, metres
  std::string trackRevision; // SHA256 of the originating T0 survey
  cv::Mat contactCovariance; // All 79 XYZ blocks including cross terms, m^2
  cv::Affine3d hallway; // Rectified Hallway optical frame from T0
  cv::Affine3d board, station; // Surveyed print and nominal camera in T0
  cv::Affine3d hallwayBoard; // Board in T0 tied to the Hallway tag registration
  cv::Affine3d stationFromBoard; // Initial optical seed for a partial print
  cv::Matx33d hallwayK, falconK, stationK;
  cv::Mat stationD;
  std::vector<PrintInfo> prints;
  std::optional<size_t> Find(const std::string& family, int id) const;
  cv::Mat tags, tagCov; // Physical corners and centre covariance in row order
  cv::Mat tagPoseCov, boardCov, desks;
  // Inward T0 unit normal and offset (m). Old maps have no second wall.
  cv::Vec4d w1Plane{};
  cv::Mat opticalTags; // Original registration, separate from physical mounts
  cv::Affine3d opticalBoard;
  cv::Affine3d StationBoard(const cv::Affine3d& mount) const
  {
    return mount * board.inv() * station * stationFromBoard;
  }
  cv::Mat hallwayTags; // T0 corners tied to the Hallway rail survey
  cv::Mat faces, vertices; // Vertex count and BGR per face, followed by XYZ rows
private:
  int Segment(double& s) const;
  cv::Affine3d PieceEnd(int index, bool incoming) const;
  cv::Mat m_rails, m_contacts, m_worldCov, m_localCov;
};
} // namespace OASIS::TRAIN
