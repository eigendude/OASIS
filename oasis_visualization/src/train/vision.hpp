/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "optical.hpp"
#include "scene.hpp"

#include <vector>
namespace OASIS::TRAIN
{
// Exposure-specific pinhole camera. Distortion follows OpenCV plumb_bob.
struct Lens
{
  cv::Affine3d optical; // Optical from J1, translation in metres
  cv::Matx33d k; // Pixel intrinsics
  cv::Vec<double, 5> d{}; // Radial and tangential coefficients
  cv::Matx<double, 6, 6> covariance{}; // XYZ and fixed axis angles, SI
  bool fisheye{}; // Four equidistant coefficients on native Falcon
  cv::Point2d Pixel(cv::Vec3d p) const;
};

// One bounded strip of metric evidence in the vehicle frame
struct Corridor
{
  int points{}; // Supported returns inside the vehicle envelope
  int tiles{}; // Occupied longitudinal slices
  double occlusion{}; // Fraction of tested rays blocked
  double coverage{}; // Fraction of rays with a metric return
  double score{}; // Occupancy times connected support
};
class Vision
{
public:
  Vision(const Scene& scene, const cv::Mat& reference);
  // Mono or NV12 at color resolution, registered optical Z in mm for depth
  void Measure(OpticalEvent& e, const Lens& lens, const cv::Mat& image);
  Corridor Occupancy(double s, const Lens& lens, const cv::Mat& depth) const;

private:
  using Outline = std::vector<cv::Point2f>;
  Outline Hull(double s, const Lens& lens) const;
  Peak Rear(double s, const Lens& lens, const cv::Mat& image) const;
  Peak Panel(double s, const Lens& lens, const cv::Mat& image) const;
  Peak Station(double s, const cv::Mat& image) const;
  using PanelGrid = std::array<std::array<cv::Point, 52>, 26>;
  const Scene& m_scene;
  cv::Mat m_reference;
  Lens m_fixed;
  std::map<double, PanelGrid> m_station;
};
} // namespace OASIS::TRAIN
