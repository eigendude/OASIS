/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "apriltag/tag_overlay.hpp"

#include <algorithm>
#include <memory>
#include <string>

#include <opencv2/imgproc.hpp>

extern "C"
{
#include <apriltag/apriltag.h>
#include <apriltag/tag36h11.h>
}

namespace OASIS::APRILTAG
{
void DrawTag(cv::Mat& image,
             std::string_view family,
             int id,
             const std::array<cv::Point2d, 4>& corners)
{
  if (family == "tag36h11" || family == "36h11")
  {
    DrawCells(image, id, corners);
    return;
  }
  std::array<cv::Point, 4> outline;
  for (size_t i = 0; i < corners.size(); ++i)
  {
    const auto& p = corners[i];
    if (!(p.x >= 0 && p.x < image.cols && p.y >= 0 && p.y < image.rows))
      return;
    outline[i] = p;
  }

  const cv::Rect bounds = cv::boundingRect(outline) & cv::Rect(cv::Point(), image.size());
  if (bounds.empty() || !cv::isContourConvex(outline))
    return;

  // The dark border keeps the outline readable over the bright end of Viridis
  const cv::Scalar cyan(255, 255, 0);
  const cv::Scalar black(0, 0, 0);
  const int thickness = std::max(1, image.rows / 360);
  cv::polylines(image, outline, true, black, 4 * thickness + 2, cv::LINE_AA);
  cv::polylines(image, outline, true, cyan, 4 * thickness, cv::LINE_AA);


  const std::string label = std::to_string(id);
  const double scale = std::max(0.4, image.rows / 1080.0);
  const cv::Size size = cv::getTextSize(label, cv::FONT_HERSHEY_SIMPLEX, scale, thickness, nullptr);
  const int x = std::clamp(bounds.x, 0, std::max(0, image.cols - size.width - thickness));
  const int y = bounds.y > size.height + 12
                    ? bounds.y - 12
                    : std::min(image.rows - 1, bounds.br().y + size.height + 12);
  cv::putText(image, label, {x, y}, cv::FONT_HERSHEY_SIMPLEX, scale, black, thickness + 3,
              cv::LINE_AA);
  cv::putText(image, label, {x, y}, cv::FONT_HERSHEY_SIMPLEX, scale, cyan, thickness, cv::LINE_AA);
}
namespace
{
cv::Rect PatternBounds(cv::Size frame, const std::array<cv::Point2d, 4>& corners)
{
  std::array<cv::Point2f, 4> points;
  for (size_t i = 0; i < points.size(); ++i)
  {
    const auto& p = corners[i];
    if (!(p.x >= 0 && p.x < frame.width && p.y >= 0 && p.y < frame.height))
      return {};
    points[i] = p;
  }
  if (!cv::isContourConvex(points))
    return {};
  auto bounds = cv::boundingRect(points);
  bounds.x -= 5;
  bounds.y -= 5;
  bounds.width += 10;
  bounds.height += 10;
  return bounds & cv::Rect(cv::Point(), frame);
}

cv::Point LabelOrigin(const cv::Rect& bounds)
{
  const int top = bounds.y - 10;
  return {bounds.x + 5, top >= 21 ? top : bounds.br().y + 24};
}

std::string Label(int id)
{
  return id ? std::to_string(id) : "0 WORLD";
}
} // namespace

cv::Rect CellBounds(cv::Size frame, int id, const std::array<cv::Point2d, 4>& corners)
{
  const auto bounds = PatternBounds(frame, corners);
  if (bounds.empty())
    return {};
  const auto origin = LabelOrigin(bounds);
  int baseline = 0;
  const auto size = cv::getTextSize(Label(id), cv::FONT_HERSHEY_SIMPLEX, .65, 5, &baseline);
  // Include the dark outline and antialiasing on either side of the text
  const cv::Rect label(origin.x - 5, origin.y - size.height - 5, size.width + 10,
                       size.height + baseline + 10);
  return (bounds | label) & cv::Rect(cv::Point(), frame);
}

void DrawCells(cv::Mat& image, int id, const std::array<cv::Point2d, 4>& corners, bool projected)
{
  static const std::unique_ptr<apriltag_family_t, decltype(&tag36h11_destroy)> family(
      tag36h11_create(), tag36h11_destroy);
  if (!family || id < 0 || static_cast<uint32_t>(id) >= family->ncodes)
    return;
  const auto bounds = PatternBounds(image.size(), corners);
  if (bounds.empty())
    return;
  std::array<cv::Point2f, 4> local;
  cv::Mat tile = image(bounds);
  std::array<cv::Point, 4> edges;
  for (size_t i = 0; i < 4; ++i)
  {
    local[i] = cv::Point2f(corners[i]) - cv::Point2f(bounds.tl());
    edges[i] = local[i] * 16.f;
  }
  const cv::Scalar turquoise(208, 224, 64);
  cv::Mat stroke = cv::Mat::zeros(tile.size(), CV_8U);
  cv::polylines(stroke, edges, true, 255, 5, cv::LINE_AA, 4);

  const std::unique_ptr<image_u8_t, decltype(&image_u8_destroy)> bitmap(
      apriltag_to_image(family.get(), id), image_u8_destroy);
  if (!bitmap || bitmap->width != 10 || bitmap->height != 10)
    return;
  const cv::Mat gray(10, 10, CV_8UC1, bitmap->buf, bitmap->stride);
  // Detector corners enclose eight cells including the one-cell ink frame.
  // Classify each camera pixel once, so neither rasterized outlines nor
  // rounding during the warp can paint the ink. The library also returns
  // a white margin, hence the extra cell when indexing the 10x10 bitmap.
  const std::array<cv::Point2f, 4> grid{{{0, 8}, {8, 8}, {8, 0}, {0, 0}}};
  const cv::Matx33d map(cv::getPerspectiveTransform(local.data(), grid.data()));
  // Reserve two values outside the binary payload for ink and paper
  constexpr uint8_t ink = 1;
  constexpr uint8_t paper = 2;
  cv::Mat mask(tile.size(), CV_8U, cv::Scalar(ink));
  for (int y = 0; y < tile.rows; ++y)
  {
    auto* row = mask.ptr<uint8_t>(y);
    for (int x = 0; x < tile.cols; ++x)
    {
      const auto p = map * cv::Vec3d(x, y, 1.);
      if (p[2] == 0)
        continue;
      const double u = p[0] / p[2], v = p[1] / p[2];
      const double inset = std::min({u, v, 8 - u, 8 - v});
      if (inset < 0)
        row[x] = paper;
      else if (inset > 1)
        row[x] = gray.at<uint8_t>(1 + int(v), 1 + int(u));
    }
  }
  if (projected)
  {
    // A held pose can differ from the next detection by a fraction of a
    // pixel. Protect a pixel on both sides of the estimated ink boundary.
    cv::Mat keep;
    cv::dilate(mask == ink, keep, cv::Mat());
    mask.setTo(ink, keep);
  }
  tile.setTo(turquoise, (stroke > 127) & (mask == paper));
  tile.setTo(cv::Scalar::all(0), mask == 0);
  tile.setTo(cv::Scalar::all(255), mask == 255);
  const auto origin = LabelOrigin(bounds);
  if (origin.y + 8 < image.rows)
  {
    const auto label = Label(id);
    cv::putText(image, label, origin, cv::FONT_HERSHEY_SIMPLEX, .65, {15, 20, 18}, 5, cv::LINE_AA);
    cv::putText(image, label, origin, cv::FONT_HERSHEY_SIMPLEX, .65, turquoise, 2, cv::LINE_AA);
  }
}
} // namespace OASIS::APRILTAG
