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
// maxFraction can further limit the margin as a fraction of optical Z.
cv::Mat PrintForeground(const cv::Mat& depthMm,
                        const cv::Rect& bounds,
                        const std::array<cv::Point2d, 4>& corners,
                        const cv::Vec4d& z,
                        cv::Mat* printMm = nullptr,
                        double maxFraction = 1.);

// Tessellate once in metres. Reproject the whole loop at each exposure.
class Rails
{
public:
  explicit Rails(const Scene& scene);
  // One supported ridge, expressed as two normal constraints. Along-track
  // motion is unobservable from a straight rail.
  struct Line
  {
    std::array<cv::Point3d, 2> xyz; // Inlier span ends in T0, m
    std::array<cv::Point2d, 2> uv; // Ridge centres in raw distorted pixels
    double slope, offset; // Residual px/px and px down at the principal point
  };
  struct Lines
  {
    std::optional<Line> near, far; // Individually visible running surfaces
    bool conflict{}; // Observed slopes or separation disagree
    int Count() const { return int(near.has_value()) + int(far.has_value()); }
  };

  // Independent gate results for one head on one unpainted exposure
  struct RidgeCheck
  {
    int sampled{}, peaks{}, inliers{},
        minimum{}; // Projectable, bright, retained and required sites
    double span{}, requiredSpan{}; // Measured and required horizontal separation in px
    const char* reason{"no_projection"}; // First failed gate, or supported
  };
  struct Inspection
  {
    RidgeCheck near, far; // Before the joint separation and endpoint checks
  };

  // Measure before painting. Recheck prior lines only for the same projection.
  Lines StationLines(const cv::Mat& bgr,
                     const cv::Affine3d& fromT0,
                     const Lens& lens,
                     const Lines& previous) const;
  // Same solver and gates with individual reasons for offline investigation
  Lines InspectStationLines(const cv::Mat& bgr,
                            const cv::Affine3d& fromT0,
                            const Lens& lens,
                            const Lines& previous,
                            Inspection& diagnostics) const;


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
