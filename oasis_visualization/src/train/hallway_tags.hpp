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
// Surveyed corners in J1 metres, in detector order and indexed by tag36h11 ID
using TagCorners = std::array<cv::Vec3d, 4>;
using HallwayTags = std::array<TagCorners, 10>;

// Upright label in pixels, avoiding occupied orbit tiles and the TV above ID 7
cv::Rect HallwayLabelBounds(cv::Size frame,
                            int id,
                            cv::Rect pattern,
                            std::span<const cv::Rect> occupied = {});

// Draw mapped prints independently of the source camera and wall. The upper
// 32 bits of each destination sample contain inverse optical metres.
void DrawOrbitTags(cv::Mat& image,
                   std::span<const TagCorners> tags,
                   const cv::Affine3d& view,
                   const Lens& lens,
                   std::span<const uint64_t> nearest);
} // namespace OASIS::TRAIN
