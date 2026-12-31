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

#include <span>
#include <utility>
#include <vector>
namespace OASIS::TRAIN
{
// Exposure-specific pinhole camera. Distortion follows OpenCV plumb_bob.
struct Lens
{
  cv::Affine3d optical; // Optical from T0, translation in metres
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
// Interpolate supported local maxima on the 2 mm side grid. Vertical
// offsets are in raw pixels in the same order as accepted candidates.
void RefineStationPeaks(std::span<Peak> candidates, std::span<const int> offsets);

class Vision
{
public:
  Vision(const Scene& scene, const cv::Mat& reference);
  // Mono, NV12 or Hallway BGR8 at color resolution, optical Z in mm for depth
  // With volume disabled, depth supplies only the shared RGB veto strip
  void Measure(OpticalEvent& e, const Lens& lens, const cv::Mat& image, bool volume = true);
  // Original BGR stripe probes at a retained mode, [x px, y px, B, G, R]
  using Probes = std::vector<std::array<int, 5>>;
  Probes Stripe(double s, const Lens& lens, const cv::Mat& image) const;
  Corridor Occupancy(double s, const Lens& lens, const cv::Mat& depth) const;

  // Eight projected corners of the side panels on the native pixel grid
  using Outline = std::vector<cv::Point2f>;
  Outline Hull(double s, const Lens& lens) const;

private:
  // Rigid axle chord at one position on the fixed survey
  struct Sample
  {
    double s; // Rear contact chainage in metres, periodic
    cv::Affine3d pose; // T0 from body, metres
    cv::Affine3d inverse; // Body from T0, metres
  };
  Sample At(double s) const;
  Peak Rear(const Sample& sample,
            const cv::Vec3d& eye,
            const Lens& lens,
            const cv::Mat& image) const;
  Peak Panel(const Sample& sample,
             const cv::Vec3d& eye,
             const Lens& lens,
             const cv::Mat& image,
             Probes* probes = nullptr) const;
  Corridor Occupancy(const Sample& sample,
                     const cv::Affine3d& camera,
                     const Lens& lens,
                     const cv::Mat& depth) const;
  // Raw hypotheses for shading or slope recovery.
  // Each pair holds chainage in metres and vertical alignment in pixels.
  using Alignments = std::vector<std::pair<double, int>>;
  Peak Station(
      double s, const cv::Mat& image, Alignments& shaded, Alignments& tilted, int& offset) const;
  // Check one common stripe slope across visible full-height columns
  Peak TiltedSide(double s, int offset, const cv::Mat& image) const;
  void RecoverStation(const cv::Mat& image,
                      const Alignments& shaded,
                      std::vector<Peak>& candidates) const;
  using PanelGrid = std::array<std::array<cv::Point, 52>, 26>;
  const Scene& m_scene;
  cv::Mat m_reference;
  std::vector<Sample> m_sweep;
  Lens m_fixed;
  std::map<double, PanelGrid> m_station;
};
} // namespace OASIS::TRAIN
