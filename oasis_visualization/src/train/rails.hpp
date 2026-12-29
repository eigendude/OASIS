/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "hud_depth.hpp"
#include "scene.hpp"

#include <array>
#include <optional>
#include <vector>

namespace OASIS::TRAIN
{
// Pinhole with optional five-coefficient plumb_bob distortion (raw Station)
struct Lens
{
  cv::Matx33d k;
  cv::Vec<double, 5> d{};
  cv::Point2d Project(const cv::Vec3d& optical) const;
};

// At table grazing angles the visible rail itself measures up to
// 90 mm closer than the survey
constexpr int FOREGROUND_MARGIN_MM = 90;

// Mask of registered foreground pixels, both input depths in uint16 mm
cv::Mat ForegroundMask(const cv::Mat& modelMm, const cv::Mat& depthMm);

// Optical depth allowance for a wall print or its label, in millimetres
double PrintMarginMm(double mm);

// Foreground mask in the print's bounding box. Corners are full-frame
// pixels in matching order with the four optical depths in metres.
cv::Mat PrintForeground(const cv::Mat& depthMm,
                        const cv::Rect& bounds,
                        const std::array<cv::Point2d, 4>& corners,
                        const cv::Vec4d& z,
                        cv::Mat* printMm = nullptr);

// Tessellate once in metres. Reproject the whole loop at each exposure.
class Rails
{
public:
  explicit Rails(const Scene& scene);
  // Render-only optical pose for rails and rolling stock. Recheck a
  // fixed alignment against both rail heads on each raw Station exposure.
  // Fall back to fromT0 without two-rail support.
  cv::Affine3d StationProjection(const cv::Mat& bgr, const cv::Affine3d& fromT0, const Lens& lens);

  // Registered depth and optional visible girder depth are in optical mm
  void Draw(cv::Mat& image,
            const cv::Affine3d& fromT0,
            const Lens& lens,
            const cv::Mat& depthMm = {},
            HudDepth* capture = nullptr,
            const cv::Mat& bridgeMm = {}) const;

private:
  enum class Feature
  {
    Rail,
    RailroadTie,
    Joint
  };

  // Five studs between rail centers, in metres
  static constexpr double halfGauge = .020;
  struct Section
  {
    // Rail contact midpoint (m) and unit transverse direction in T0
    cv::Vec3d center, across;
    cv::Vec3d down; // Registered rail top to sleeper top
    // Offsets (m) to the two longitudinal edges of a tie top.
    // Zero between ties. Adjacent pieces can have different grades.
    cv::Vec3d back, front;
    Feature feature;
    // Vertical support depth below a joint tie, metres above the table
    double support{0};
  };
  struct StationAlignment
  {
    // Original and corrected optical-from-T0 transforms (metres)
    cv::Affine3d mount, projection;
    Lens lens;
    // Common slope (px/px) and vertical shifts at cx (px, positive down)
    double slope, front, back;
  };
  std::optional<StationAlignment> m_station;
  std::vector<Section> m_sections;
};

// The fixed print is always present. Only complete observations add markers.
void DrawStationBoard(cv::Mat& image,
                      const cv::Affine3d& fromBoard,
                      const Lens& lens,
                      const std::vector<cv::Point2f>& corners);

enum class BoardStyle
{
  Train,
  Hallway
};

// Transfer the Station observation to the surveyed wall plane for rectified views.
void DrawProjectedBoard(cv::Mat& image,
                        const cv::Affine3d& fromBoard,
                        const Lens& lens,
                        const Scene& scene,
                        BoardStyle style,
                        const std::vector<cv::Point2f>& corners,
                        const cv::Mat& depthMm = {},
                        HudDepth* capture = nullptr);
} // namespace OASIS::TRAIN
