/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "ImagePreview.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <utility>

#include <opencv2/imgproc.hpp>

cv::Mat OASIS::IMAGE::ResizePreview(const cv::Mat& source, cv::Size bounds, bool depth)
{
  const double scale = std::min({1.0, static_cast<double>(bounds.width) / source.cols,
                                 static_cast<double>(bounds.height) / source.rows});
  if (scale == 1.0)
    return source;
  const cv::Size size{std::max(1, static_cast<int>(std::lround(source.cols * scale))),
                      std::max(1, static_cast<int>(std::lround(source.rows * scale)))};
  cv::Mat preview;
  cv::resize(source, preview, size, 0, 0, depth ? cv::INTER_NEAREST : cv::INTER_AREA);
  return preview;
}

cv::Mat OASIS::IMAGE::MakeVideoPreview(const cv::Mat& preview, cv::Size frameSize)
{
  cv::Mat display = ResizePreview(preview, frameSize, preview.type() == CV_16UC1);
  if (display.type() == CV_16UC1)
  {
    // Use the 99th percentile of nonzero samples as white, with 256-value
    // bins. Ignore missing depth and isolated bright infrared reflections
    std::array<size_t, 256> histogram{};
    size_t samples = 0;
    for (int y = 0; y < display.rows; ++y)
    {
      const auto* row = display.ptr<uint16_t>(y);
      for (int x = 0; x < display.cols; ++x)
      {
        if (row[x] != 0)
        {
          ++histogram[row[x] >> 8];
          ++samples;
        }
      }
    }

    size_t rank = samples - samples / 100;
    size_t bin = 0;
    while (bin + 1 < histogram.size() && rank > histogram[bin])
      rank -= histogram[bin++];

    cv::Mat grayscale;
    const double white = static_cast<double>((bin << 8) | 255);
    display.convertTo(grayscale, CV_8U, 255.0 / white);
    display = std::move(grayscale);
  }

  // Publish all previews with the same BGR8 input format. ROS video viewers
  // can then use their native H.264 path for grayscale tiles as well as color
  if (display.type() == CV_8UC1)
  {
    cv::Mat bgr;
    cv::cvtColor(display, bgr, cv::COLOR_GRAY2BGR);
    display = std::move(bgr);
  }

  if (display.size() == frameSize)
    return display;

  const int horizontal = frameSize.width - display.cols;
  const int vertical = frameSize.height - display.rows;
  cv::Mat framed;
  cv::copyMakeBorder(display, framed, vertical / 2, vertical - vertical / 2, horizontal / 2,
                     horizontal - horizontal / 2, cv::BORDER_CONSTANT);
  return framed;
}
