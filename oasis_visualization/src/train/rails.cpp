/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "rails.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
cv::Point2d Lens::Project(const cv::Vec3d& optical) const
{
  const double x = optical[0] / optical[2], y = optical[1] / optical[2];
  const double rr = x * x + y * y;
  const double scale = 1 + rr * (d[0] + rr * (d[1] + rr * d[4]));
  const double u = x * scale + 2 * d[2] * x * y + d[3] * (rr + 2 * x * x);
  const double v = y * scale + 2 * d[3] * x * y + d[2] * (rr + 2 * y * y);
  return {k(0, 0) * u + k(0, 2), k(1, 1) * v + k(1, 2)};
}

Rails::Rails(const Scene& scene)
{
  // Eight spans per 16-stud segment put four sleepers at odd samples.
  for (int i = 0; i < scene.JointCount() - 1; ++i)
  {
    const double start = scene.Distance(i);
    const double step = (scene.Distance(i + 1) - start) / 8;
    for (int j = 0; j < 8; ++j)
    {
      const double s = start + step * j;
      const auto direction = scene.Point(s + .001) - scene.Point(s - .001);
      const auto across = cv::normalize(cv::Vec3d(-direction[1], direction[0], 0));
      m_sections.push_back({scene.Point(s), across, j % 2 == 1});
    }
  }
}

void Rails::Draw(cv::Mat& image, const cv::Affine3d& fromJ1, const Lens& lens) const
{
  // Five studs between rail centers, eight across a sleeper. Rail heads
  // are 4 mm wide. Sleepers are one stud wide and below the running plane.
  constexpr double halfGauge = .020, halfSleeper = .032;
  struct Span
  {
    double depth;
    cv::Point left, right, nextLeft, nextRight;
    cv::Point a, b;
    bool sleeper;
  };
  std::vector<Span> visible;
  const cv::Vec3d down = fromJ1.rotation() * cv::Vec3d(0, 0, -.006);
  for (size_t i = 0; i < m_sections.size(); ++i)
  {
    const auto& x = m_sections[i];
    const auto& y = m_sections[(i + 1) % m_sections.size()];
    const auto center = fromJ1 * x.center;
    const auto next = fromJ1 * y.center;
    // Cull before perspective division, especially behind Station
    if (std::min(center[2], next[2]) < .075 || std::abs(center[0]) > 2 * center[2] ||
        std::abs(center[1]) > 1.6 * center[2])
      continue;
    const auto mid = lens.Project(center);
    const double margin = .06 * lens.k(0, 0) / center[2];
    if (mid.x < -margin || mid.x >= image.cols + margin || mid.y < -margin ||
        mid.y >= image.rows + margin)
      continue;
    const auto dx = fromJ1.rotation() * x.across;
    const auto dy = fromJ1.rotation() * y.across;
    visible.push_back({center[2], lens.Project(center - dx * halfGauge),
                       lens.Project(center + dx * halfGauge), lens.Project(next - dy * halfGauge),
                       lens.Project(next + dy * halfGauge),
                       lens.Project(center + down - dx * halfSleeper),
                       lens.Project(center + down + dx * halfSleeper), x.sleeper});
  }
  if (visible.empty())
    return;
  std::sort(visible.begin(), visible.end(),
            [](const auto& a, const auto& b) { return a.depth > b.depth; });
  cv::Mat layer = image.clone();
  for (const auto& span : visible)
  {
    if (!span.sleeper)
      continue;
    const double scale = lens.k(0, 0) / span.depth;
    const int tie = std::max(1, cvRound(.008 * scale));
    cv::line(layer, span.a, span.b, {28, 26, 24}, tie + 2, cv::LINE_AA);
    cv::line(layer, span.a, span.b, {109, 100, 91}, tie, cv::LINE_AA);
    if (tie >= 3)
    {
      const auto offset = (span.b - span.a) * .0625;
      for (const auto& stud : {span.a + offset, span.b - offset})
      {
        const int radius = std::max(1, cvRound(.0024 * scale));
        cv::circle(layer, stud, radius, {62, 56, 50}, -1, cv::LINE_AA);
        cv::circle(layer, stud, radius, {175, 163, 148}, 1, cv::LINE_AA);
      }
    }
  }
  // Draw both flanges first to keep the silver running surfaces continuous
  for (int pass = 0; pass < 2; ++pass)
  {
    for (const auto& span : visible)
    {
      const int width = std::max(1, cvRound(.004 * lens.k(0, 0) / span.depth));
      const auto color = pass ? cv::Scalar(245, 235, 214) : cv::Scalar(68, 56, 43);
      const int size = pass ? width : width + 2;
      cv::line(layer, span.left, span.nextLeft, color, size, cv::LINE_AA);
      cv::line(layer, span.right, span.nextRight, color, size, cv::LINE_AA);
    }
  }
  cv::addWeighted(layer, .76, image, .24, 0, image);
}

void DrawBoard(cv::Mat& image, const std::vector<cv::Point2f>& corners)
{
  std::vector<cv::Point2f> found = corners;
  if (found.empty())
  {
    // A parked car covers the bottom of the 9 by 7 print. Search only
    // the top of the known Station mount, on the high-contrast red channel.
    const cv::Rect top(118, 0, 377, 148);
    cv::Mat red;
    cv::extractChannel(image(top), red, 2);
    cv::GaussianBlur(red, red, {5, 5}, 1);
    cv::normalize(red, red, 0, 255, cv::NORM_MINMAX);
    if (!cv::findChessboardCorners(red, {8, 3}, found,
                                   cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE))
      return;
    for (auto& p : found)
      p += cv::Point2f(top.tl());
  }
  if (found.size() != 48 && found.size() != 24)
    return;
  const int rows = static_cast<int>(found.size() / 8) + 1;
  std::vector<cv::Point2f> grid;
  for (int y = 1; y < rows; ++y)
    for (int x = 1; x < 9; ++x)
      grid.emplace_back(x, y);
  const auto h = cv::findHomography(grid, found);
  if (h.empty())
    return;
  std::vector<cv::Point2f> predicted;
  cv::perspectiveTransform(grid, predicted, h);
  if (!(cv::norm(predicted, found, cv::NORM_INF) < 4))
    return;
  grid.clear();
  for (int y = 0; y <= rows; ++y)
    for (int x = 0; x <= 9; ++x)
      grid.emplace_back(x, y);
  cv::perspectiveTransform(grid, predicted, h);
  cv::Mat layer = image.clone();
  for (int y = 0; y < rows; ++y)
    for (int x = 0; x < 9; ++x)
    {
      const int i = 10 * y + x;
      const cv::Point cell[] = {predicted[i], predicted[i + 1], predicted[i + 11],
                                predicted[i + 10]};
      cv::fillConvexPoly(layer, cell, 4, cv::Scalar::all((x + y) % 2 ? 238 : 12), cv::LINE_AA);
    }
  cv::addWeighted(layer, .64, image, .36, 0, image);
  const std::vector<cv::Point> edge = {predicted[0], predicted[9], predicted.back(),
                                       predicted[10 * rows]};
  cv::polylines(image, edge, true, {208, 224, 64}, 2, cv::LINE_AA);
}
} // namespace OASIS::TRAIN
