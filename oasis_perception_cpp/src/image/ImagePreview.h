/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <opencv2/core/mat.hpp>

namespace OASIS::IMAGE
{
// Fit within the tile without enlarging the source. Sample depth without
// averaging invalid (zero) and valid measurements
cv::Mat ResizePreview(const cv::Mat& source, cv::Size bounds, bool depth);

// Fit a resized preview in a fixed BGR8 encoder frame. Convert 16-bit
// grayscale to display luminance while keeping invalid depth black
cv::Mat MakeVideoPreview(const cv::Mat& preview, cv::Size frameSize);
} // namespace OASIS::IMAGE
