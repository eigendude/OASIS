/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "scene.hpp"

#include <array>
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

// Mask of registered foreground pixels, both input depths in uint16 mm
cv::Mat ForegroundMask(const cv::Mat& modelMm, const cv::Mat& depthMm);

// Foreground mask in the print's bounding box. Corners are full-frame
// pixels in matching order with the four optical depths in metres.
cv::Mat PrintForeground(const cv::Mat& depthMm,
                        const cv::Rect& bounds,
                        const std::array<cv::Point2d, 4>& corners,
                        const cv::Vec4d& z);

// Rail contact center, transverse direction and sleeper placement in J1
struct Section
{
  cv::Vec3d center, across;
  bool sleeper;
};

// Tessellate once in metres. Reproject the whole loop at each exposure.
class Rails
{
public:
  explicit Rails(const Scene& scene);
  void Draw(cv::Mat& image,
            const cv::Affine3d& fromJ1,
            const Lens& lens,
            const cv::Mat& depthMm = {}) const;

private:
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
                        const cv::Mat& depthMm = {});
} // namespace OASIS::TRAIN
