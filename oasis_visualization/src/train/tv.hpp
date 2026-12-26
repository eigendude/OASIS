/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <span>

#include <opencv2/core.hpp>
#include <opencv2/core/affine.hpp>

namespace OASIS::TRAIN
{
// One measured pose persisted independently of the static room survey
struct SavedDisplay
{
  int64_t stamp; // Original Falcon exposure in positive ROS nanoseconds
  cv::Affine3d panel; // T0 from active rectangle centre, metres
};

// Only the explicit migration input may contain an untagged J1 record
SavedDisplay ReadDisplay(std::istream& input, bool legacyJ1);
void WriteDisplay(std::ostream& output, const SavedDisplay& value);

// Active rectangle in metres for the nominal 50 inch, 16:9 panel
constexpr double TV_WIDTH = 1.107;
constexpr double TV_HEIGHT = TV_WIDTH * 9 / 16;

// Four measured ink corners in T0 metres, in detector order
std::array<cv::Vec3d, 4> TvTagCorners(const cv::Affine3d& panel);

// Coordinates at the display centre. X right, Y up, Z towards the viewer.
struct Display
{
  std::optional<cv::Affine3d> inT0; // Retained even when video stops
  cv::Mat bgr; // Latest decoded screen with row zero at the top

  // Limit both steady-clock receipt age and signed exposure mismatch
  static bool Fresh(std::chrono::nanoseconds age, std::chrono::nanoseconds skew)
  {
    constexpr auto timeout = std::chrono::milliseconds(750);
    return age >= age.zero() && age < timeout && skew > -timeout && skew < timeout;
  }
};

// Shared aperture for the video and the housing in one destination eye
struct ScreenProjection
{
  ScreenProjection(const cv::Matx33d& k, const cv::Affine3d& panel);

  // Test a pixel mapped by inverse to (panel X/Z, panel Y/Z, 1/Z)
  static bool Contains(const cv::Vec3d& p);

  cv::Matx33d plane; // Active face (x, y, 1) in metres to homogeneous pixels
  cv::Matx33d inverse; // Homogeneous pixel to panel when frontVisible
  bool frontVisible; // Eye in front of the screen with an invertible projection
};

struct DisplayFix
{
  cv::Affine3d inT0; // Centre and axes of the fitted active rectangle
  double rms; // Falcon grid RMS in pixels before the Hallway correction
  double edge; // Median front rim residual after correction in metres
  size_t samples; // Kinect side pixels on accepted scanlines
  cv::Vec3d shift; // Centre offset in Falcon panel axes, metres (X, 0, Z)
  cv::Affine3d hallwayInT0; // Hallway optical pose used for this fit, metres
};

// Horizontal T0 displacement (metres) of the left bezel at matching
// heights. An obscured or poorly supported edge has no measurement.
std::optional<cv::Vec2d> BezelShift(const cv::Affine3d& panel,
                                    const cv::Mat& depthMm,
                                    const cv::Matx33d& hallwayK,
                                    const cv::Affine3d& hallwayInT0);

// Wait for a displaced edge to settle before requesting a fresh grid
class DisplayMotion
{
public:
  // Bind the saved edge to the Hallway pose used for the accepted grid
  void Calibrated(const cv::Affine3d& hallwayInT0);

  // Break the dwell without forgetting where the bezel was observed
  void Interrupt() { m_anchor.reset(); }

  // Supply the depth exposure time, BezelShift in metres and the two
  // transforms used to measure it. A missing edge breaks the dwell.
  bool Update(std::chrono::nanoseconds stamp,
              std::optional<cv::Vec2d> shift,
              const cv::Affine3d& panel,
              const cv::Affine3d& hallwayInT0);

private:
  std::optional<cv::Affine3d> m_reference;
  std::optional<cv::Vec2d> m_anchor;
  std::chrono::nanoseconds m_since{};
  std::chrono::nanoseconds m_last{};
};

// Fit the grid in Falcon and anchor the near front edge in Hallway.
// The previous T0 pose, if known, only guides the image search
std::optional<DisplayFix> LocateDisplay(const cv::Mat& falcon,
                                        const cv::Matx33d& falconK,
                                        const cv::Affine3d& falconInT0,
                                        const cv::Mat& depthMm,
                                        const cv::Matx33d& hallwayK,
                                        const cv::Affine3d& hallwayInT0,
                                        const std::optional<cv::Affine3d>& previousPanel = {});

// Project in the destination view. Depth is live optical mm or packed orbit
// depth and colour, with the positive inverse metres in the upper 32 bits.
// Optionally record the visible panel depth in the live HUD paint map.
void DrawDisplay(cv::Mat& image,
                 const Display& display,
                 const cv::Matx33d& k,
                 const cv::Affine3d& fromT0,
                 const cv::Mat& depthMm,
                 std::span<uint64_t> orbit = {},
                 cv::Mat* paintedMm = nullptr);
} // namespace OASIS::TRAIN
