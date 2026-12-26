/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "world/lifecycle.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/core/affine.hpp>

namespace OASIS::CONES
{
// Upright miniature height supplied by the operator, in metres
inline constexpr double HEIGHT = .035;
using Covariance = cv::Matx<double, 6, 6>;

struct Exposure
{
  std::string camera, frame; // Source name and optical frame
  int64_t ns{}; // Exposure on the shared ROS clock
  cv::Affine3d pose; // T0 from optical, metres
  Covariance covariance{}; // Camera XYZ and fixed-axis angles, SI
  cv::Matx33d k{}; // Intrinsics of the pinhole search image, px
  bool independent{true}, unsettled{}; // Lease and motion of the camera
  int64_t generation{}, revision{}; // Camera epoch and map publication ns
};

struct Observation
{
  Exposure source;
  cv::Point2d base; // Pixel centre of the bottom of the upright axis
  double height{}, score{}; // Expected pixels and contrast rank or neural logit
  cv::Matx22d noise{}; // Model covariance of the base, px squared
  cv::Matx<double, 3, 6> poseJacobian{}; // XYZ per m or rad
  cv::Matx<double, 3, 2> pixelJacobian{}; // XYZ per pixel
  std::array<float, 8> features{}; // Neural embedding, unused by optical templates
};

// Competition for one ray across the pairwise geometric gates
enum class Competition
{
  None, // At most one admissible partner per other eye
  Multiple, // Feasible alternatives, separated in association cost
  NearTie // A competing cost is within one pixel of residual per eye
};

struct Fix
{
  uint64_t id{}; // Process-local, zero before association
  cv::Vec3d position{}; // Footprint centre, metres in T0
  cv::Matx33d covariance{}, pixel{}; // Total envelope and image part, m^2
  cv::Vec3d support{}; // Mono XYZ derivative per metre of support height
  std::vector<Observation> views; // One unaveraged observation per camera
  WORLD::State state{WORLD::State::Confirmed}; // Display state at map publication
  Competition competition{}; // Worst pairwise ambiguity among the views
};

bool Valid(const Exposure& source);
std::vector<Observation> Detect(const cv::Mat& bgr,
                                const Exposure& source,
                                std::span<const cv::Affine3d> desks);
// Fast ray solve for hypothesis testing before differentiating a selected fix
std::optional<cv::Vec3d> Intersection(const std::vector<Observation>& views);
std::optional<Fix> Locate(std::vector<Observation> views);

// One per optical grid. Only confirmed direct detections train a patch.
class Detector
{
public:
  std::vector<Observation> Measure(const cv::Mat& bgr,
                                   const Exposure& source,
                                   std::span<const cv::Affine3d> desks);

private:
  struct Reference
  {
    cv::Vec3d anchor;
    cv::Mat patch;
    int64_t last{};
    int hits{};
    double height{}, score{};
  };
  std::vector<Reference> m_refs;
};

class Map
{
public:
  // Use only distinct exposures. An empty update is negative evidence.
  void Update(const std::string& camera, int64_t ns, std::vector<Observation> observed);
  std::vector<Fix> At(int64_t now);
  // Same source confirmation and expiry as At, before multi-eye association
  std::vector<Observation> Confirmed(int64_t now);

private:
  struct Track
  {
    Observation sample;
    uint64_t id{};
    int64_t last{};
    int hits{};
    int misses{};
  };
  std::vector<Track> m_tracks;
  std::vector<std::pair<std::string, int64_t>> m_latest;
  uint64_t m_next{1};
};
} // namespace OASIS::CONES
