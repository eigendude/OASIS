/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "depth_mesh.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
namespace
{
// Half the Fredrik tabletop dimensions, in metres
constexpr float HALF_LENGTH = 1.38430f / 2;
constexpr float HALF_WIDTH = .720725f / 2;

// Clear the measured desktop scatter while retaining the 19.2 mm rails
constexpr float MIN_HEIGHT = .012f;

// Group adjacent Kinect samples in 8 px cells on the HD grid. Require
// some part of a group within 25 cm of its support, so a tall object can
// extend above the back edge without also selecting the overhead display.
constexpr int CELL = 8;
constexpr float SUPPORT_HEIGHT = .25f;

// Cover registration gaps of about two native depth pixels on the HD grid
constexpr int RADIUS = 10;

constexpr uint8_t BACKGROUND = 1;
constexpr uint8_t OBJECT = 2;

// Classify missing pixels from real measurements only. Search by image
// distance and break ties in favor of the smaller optical Z in mm.
uint16_t NearestObject(const cv::Mat& samples, const cv::Mat& depth, int x, int y)
{
  static const auto offsets = []
  {
    std::vector<cv::Point> result;
    for (int j = -RADIUS; j <= RADIUS; ++j)
      for (int i = -RADIUS; i <= RADIUS; ++i)
        if (i * i + j * j <= RADIUS * RADIUS && (i || j))
          result.emplace_back(i, j);
    std::sort(result.begin(), result.end(),
              [](cv::Point a, cv::Point b) { return a.dot(a) < b.dot(b); });
    return result;
  }();

  int distance = RADIUS * RADIUS;
  int nearest = 0;
  bool object = false;
  for (auto delta : offsets)
  {
    if (delta.dot(delta) > distance)
      break;
    const cv::Point p(x + delta.x, y + delta.y);
    if (p.x < 0 || p.y < 0 || p.x >= samples.cols || p.y >= samples.rows)
      continue;
    const auto sample = samples.at<uint8_t>(p);
    if (!sample)
      continue;
    const int mm = depth.at<uint16_t>(p);
    if (!nearest || mm < nearest)
    {
      distance = delta.dot(delta);
      nearest = mm;
      object = sample == OBJECT;
    }
  }
  return object ? nearest : 0;
}
} // namespace

cv::Mat TabletopMask(const cv::Mat& viridis,
                     const cv::Mat& depthMm,
                     const cv::Affine3d& fromT0,
                     const Lens& lens,
                     std::span<const cv::Affine3d> desks,
                     cv::Mat* objectMm)
{
  if (desks.empty() || depthMm.type() != CV_16U || depthMm.size() != viridis.size())
    return {};

  // Rotate the unit-Z pixel ray into T0 and scale millimetres to metres
  const auto toWorld = fromT0.inv();
  const cv::Matx33f rays = toWorld.rotation() * lens.k.inv() * .001;
  const cv::Vec3f origin = toWorld.translation();
  std::vector<cv::Affine3f> local;
  for (const auto& desk : desks)
    local.emplace_back(desk.inv().matrix);

  // Sample codes are 0 for missing, 1 for background and 2 for objects
  cv::Mat samples = cv::Mat::zeros(depthMm.size(), CV_8U);
  cv::Mat cells =
      cv::Mat::zeros((samples.rows + CELL - 1) / CELL, (samples.cols + CELL - 1) / CELL, CV_8U);
  // Give each worker whole cell rows so group flags have one writer
  auto classify = [&](const cv::Range& rows)
  {
    for (int y = rows.start * CELL; y < std::min(rows.end * CELL, samples.rows); ++y)
    {
      const auto* depth = depthMm.ptr<uint16_t>(y);
      const auto* bgr = viridis.ptr<cv::Vec3b>(y);
      auto* sample = samples.ptr<uint8_t>(y);
      auto* cell = cells.ptr<uint8_t>(y / CELL);
      const cv::Vec3f start = rays * cv::Vec3f(0, y, 1);
      const cv::Vec3f step(rays(0, 0), rays(1, 0), rays(2, 0));
      for (int x = 0; x < samples.cols; ++x)
      {
        if (!depth[x] || bgr[x] == cv::Vec3b())
          continue;
        sample[x] = BACKGROUND;
        const auto world = origin + (start + step * x) * depth[x];
        if (world[1] <= WALL_Y)
          continue;
        for (const auto& desk : local)
        {
          const auto p = desk * world;
          if (std::abs(p[0]) > HALF_LENGTH || std::abs(p[1]) > HALF_WIDTH || p[2] <= MIN_HEIGHT)
            continue;
          sample[x] = OBJECT;
          // Nonzero cells touch an object, 2 also marks a possible base
          cell[x / CELL] |= p[2] <= SUPPORT_HEIGHT ? 2 : 1;
          break;
        }
      }
    }
  };
  cv::parallel_for_(cv::Range(0, cells.rows), classify);

  cv::Mat groups;
  const int count = cv::connectedComponents(cells, groups);
  std::vector<bool> supported(count);
  for (int y = 0; y < cells.rows; ++y)
    for (int x = 0; x < cells.cols; ++x)
      if (cells.at<uint8_t>(y, x) & 2)
        supported[groups.at<int>(y, x)] = true;

  // Remove detached groups before filling gaps across cell boundaries
  for (int y = 0; y < cells.rows; ++y)
    for (int x = 0; x < cells.cols; ++x)
      if (cells.at<uint8_t>(y, x) && !supported[groups.at<int>(y, x)])
      {
        const cv::Rect cell(x * CELL, y * CELL, CELL, CELL);
        auto patch = samples(cell & cv::Rect(cv::Point(), samples.size()));
        patch.setTo(BACKGROUND, patch == OBJECT);
      }

  // Dilation only bounds the search. A closer wall or desk sample must
  // still win over an object, and a filled pixel cannot seed another fill.
  cv::Mat mask;
  const int width = 2 * RADIUS + 1;
  cv::dilate(samples, mask, cv::getStructuringElement(cv::MORPH_RECT, {width, width}));
  // A filled color pixel travels with its supporting sample during an
  // orbit. It never becomes a measurement for foreground clipping.
  if (objectMm)
    *objectMm = cv::Mat::zeros(depthMm.size(), CV_16U);
  // Rows share only the immutable source measurements
  cv::parallel_for_(cv::Range(0, mask.rows),
                    [&](const cv::Range& rows)
                    {
                      for (int y = rows.start; y < rows.end; ++y)
                      {
                        auto* out = mask.ptr<uint8_t>(y);
                        const auto* sample = samples.ptr<uint8_t>(y);
                        for (int x = 0; x < mask.cols; ++x)
                        {
                          uint16_t z = 0;
                          if (sample[x] == OBJECT)
                            z = depthMm.at<uint16_t>(y, x);
                          else if (!sample[x] && out[x] == OBJECT)
                            z = NearestObject(samples, depthMm, x, y);
                          if (objectMm)
                            objectMm->at<uint16_t>(y, x) = z;
                          out[x] = z ? 255 : 0;
                        }
                      }
                    });
  return mask;
}
} // namespace OASIS::TRAIN
