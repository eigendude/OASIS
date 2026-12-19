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

namespace
{
// Match the Train HUD's nearest-neighbor sampling of the generated tag grid
constexpr int PIXELS_PER_CELL = 8;

void DrawPattern(cv::Mat& image,
                 int id,
                 const std::array<cv::Point2d, 4>& corners,
                 const cv::Rect& bounds)
{
  static const std::unique_ptr<apriltag_family_t, decltype(&tag36h11_destroy)> family(
      tag36h11_create(), tag36h11_destroy);
  if (!family || id < 0 || static_cast<uint32_t>(id) >= family->ncodes)
    return;

  const std::unique_ptr<image_u8_t, decltype(&image_u8_destroy)> tag(
      apriltag_to_image(family.get(), id), image_u8_destroy);
  if (!tag)
    return;

  const cv::Mat gray(tag->height, tag->width, CV_8UC1, tag->buf, tag->stride);
  cv::Mat scaled, bgr;
  cv::resize(gray, scaled, {}, PIXELS_PER_CELL, PIXELS_PER_CELL, cv::INTER_NEAREST);
  cv::cvtColor(scaled, bgr, cv::COLOR_GRAY2BGR);

  // The detector starts at the bottom left. The bitmap starts at the top left.
  const float right = static_cast<float>(bgr.cols - 1);
  const float bottom = static_cast<float>(bgr.rows - 1);
  const std::array<cv::Point2f, 4> source{{{0, bottom}, {right, bottom}, {right, 0}, {0, 0}}};
  std::array<cv::Point2f, 4> target;
  for (size_t i = 0; i < corners.size(); ++i)
    target[i] = cv::Point2f(corners[i]) - cv::Point2f(bounds.tl());
  const cv::Mat transform = cv::getPerspectiveTransform(source.data(), target.data());
  cv::Mat tile = image(bounds);
  cv::warpPerspective(bgr, tile, transform, tile.size(), cv::INTER_NEAREST, cv::BORDER_TRANSPARENT);
}
} // namespace

namespace OASIS::APRILTAG
{
void DrawTag(cv::Mat& image,
             std::string_view family,
             int id,
             const std::array<cv::Point2d, 4>& corners)
{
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
  if (family == "tag36h11" || family == "36h11")
    DrawPattern(image, id, corners, bounds);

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

void DrawCells(cv::Mat& image, int id, const std::array<cv::Point2d, 4>& corners)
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
  cv::fillConvexPoly(stroke, edges, 0, cv::LINE_8, 4);
  tile.setTo(turquoise, stroke > 127);
  const std::unique_ptr<image_u8_t, decltype(&image_u8_destroy)> bitmap(
      apriltag_to_image(family.get(), id), image_u8_destroy);
  if (!bitmap || bitmap->width != 10 || bitmap->height != 10)
    return;
  const cv::Mat gray(10, 10, CV_8UC1, bitmap->buf, bitmap->stride);
  cv::Mat cells;
  cv::cvtColor(gray(cv::Rect(2, 2, 6, 6)), cells, cv::COLOR_GRAY2BGR);
  // The measured corners are one cell beyond the data, on the outside
  // edge of the black ink. Source pixel centers are integral coordinates.
  const std::array<cv::Point2f, 4> source{
      {{-1.5f, 6.5f}, {6.5f, 6.5f}, {6.5f, -1.5f}, {-1.5f, -1.5f}}};
  cv::warpPerspective(cells, tile, cv::getPerspectiveTransform(source.data(), local.data()),
                      tile.size(), cv::INTER_NEAREST, cv::BORDER_TRANSPARENT);
  const auto origin = LabelOrigin(bounds);
  if (origin.y + 8 < image.rows)
  {
    const auto label = Label(id);
    cv::putText(image, label, origin, cv::FONT_HERSHEY_SIMPLEX, .65, {15, 20, 18}, 5, cv::LINE_AA);
    cv::putText(image, label, origin, cv::FONT_HERSHEY_SIMPLEX, .65, turquoise, 2, cv::LINE_AA);
  }
}
} // namespace OASIS::APRILTAG
