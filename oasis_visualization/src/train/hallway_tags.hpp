/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "rails.hpp"
#include "registration.hpp"

#include <span>

namespace OASIS::TRAIN
{
struct TagCorners
{
  std::array<cv::Vec3d, 4> points{};
  PrintInfo info;
  cv::Vec3d& operator[](size_t i) { return points[i]; }
  const cv::Vec3d& operator[](size_t i) const { return points[i]; }
};
using HallwayTags = std::vector<TagCorners>;

// Upright label in pixels, avoiding occupied orbit tiles and the TV above its hanging sheet
cv::Rect HallwayLabelBounds(cv::Size frame,
                            int id,
                            cv::Rect pattern,
                            std::span<const cv::Rect> occupied = {},
                            bool television = false);

// Draw mapped prints independently of the source camera and wall. The upper
// 32 bits of each destination sample contain inverse optical metres.
void DrawOrbitTags(cv::Mat& image,
                   std::span<const TagCorners> tags,
                   const cv::Affine3d& view,
                   const Lens& lens,
                   std::span<const uint64_t> nearest);
} // namespace OASIS::TRAIN
