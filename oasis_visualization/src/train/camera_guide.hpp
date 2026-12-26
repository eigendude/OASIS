/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "depth_mesh.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace OASIS::TRAIN
{
// Native normalized lens models, independent of the rectified HUD grid
using PlumbBob = cv::Vec<double, 5>;
struct FisheyeLens
{
  cv::Matx33d k; // Raw pixel intrinsics, positive focal lengths
  cv::Vec4d d; // Four equidistant coefficients in ascending order
  cv::Matx33d r; // Rotation from raw rays to the Full optical frame
  bool operator==(const FisheyeLens&) const = default;
};

// Instances of the same physical mesh at one rendered exposure
struct GuideOccluders
{
  const DepthMesh* mesh{}; // Borrowed metre-scale geometry, null if absent
  std::vector<cv::Affine3d> poses; // Mesh to T0, metres, one per instance
};

// Cached coverage in physical camera coordinates (metres right, down,
// forward). W0 bounds T0 Y. An optional W1 uses the inward unit normal
// and offset in metres from the room map. Zero leaves W1 unbounded.
class CameraGuide
{
public:
  // Sample each half of the HD grid in approximately 60 pixel steps.
  // Include the principal point even for an off-centre calibration.
  static constexpr int COLS = 33;
  static constexpr int ROWS = 19;
  static constexpr double RANGE = .50;

  CameraGuide(cv::Size grid, const cv::Matx33d& rectified, cv::Vec4d w1Plane = {});

  // Raw cameras use the undistorted pixel boundary at the reference Z
  static std::optional<CameraGuide> Raw(cv::Size grid, const Lens& native, cv::Vec4d w1Plane = {});
  static std::optional<CameraGuide> Wide(cv::Size grid,
                                         const FisheyeLens& native,
                                         cv::Vec4d w1Plane = {});
  size_t RimSize() const { return m_rim.size(); }
  const cv::Vec3d& Rim(size_t i) const { return m_points[m_rim[i]]; }

  // Rebuild only for a changed calibration. Reject unusable projections.
  bool Matches(const PlumbBob& distortion) const { return m_distortion == distortion; }
  bool SetDistortion(const PlumbBob& distortion);
  const cv::Vec3d& Point(int col, int row) const { return m_points[row * COLS + col]; }
  double NearestZ(const cv::Affine3d& camera) const;
  cv::Rect Bounds(cv::Size size, const cv::Affine3d& camera, const Lens& lens) const;

  // Clip in T0 before near-plane clipping in the destination lens. The
  // view maps T0 into the destination eye. Optical maps the emitting
  // camera into T0. Tint leaves inverse depth and surface flags intact.
  void Draw(cv::Size size,
            const cv::Affine3d& view,
            const cv::Affine3d& optical,
            const Lens& lens,
            std::span<uint64_t> pixels,
            const cv::Vec3d& bgr,
            double opacity = 1.,
            const GuideOccluders& desks = {}) const;

private:
  CameraGuide() = default;
  void UpdateBounds();

  cv::Size m_grid;
  cv::Matx33d m_rectified;
  cv::Vec4d m_w1{};
  std::optional<PlumbBob> m_distortion;
  std::vector<cv::Vec3d> m_points;
  std::vector<cv::Vec3i> m_faces;
  std::vector<int> m_rim;
  std::array<int, 4> m_corners;
  // Cone enclosing the curved cap, with its base at maximum optical Z
  std::array<cv::Vec3d, 5> m_bounds{};
};
} // namespace OASIS::TRAIN
