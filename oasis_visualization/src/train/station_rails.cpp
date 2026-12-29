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
#include <limits>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
namespace
{
// Raw Station pixels. Stay inside the tracker search and leave room for
// dark shoulders on either side of a 4 mm rail head (about 7 px wide).
constexpr int search = 14;
constexpr int shoulder = 5;

double Median(std::vector<double>& values)
{
  auto mid = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), mid, values.end());
  return *mid;
}

struct Ridge
{
  // Horizontal pixel relative to the principal point and vertical
  // displacement from the surveyed rail, positive down in raw pixels
  double x, dy;
};

struct Rail
{
  int visible{};
  std::vector<Ridge> peaks;

  void Sample(const cv::Mat& gray, const cv::Point2d& p, double cx)
  {
    constexpr int margin = search + shoulder;
    if (!(p.x >= 2 && p.x < gray.cols - 2 && p.y >= margin && p.y < gray.rows - margin - 1))
      return;
    ++visible;
    const cv::Point center(p);
    // Ten gray levels after spatial averaging resolves the shadowed rail
    // under the car. Require contrast on both sides to reject steps.
    int best = 9, row = -1, last = -1;
    for (int y = center.y - search; y <= center.y + search; ++y)
    {
      const int contrast =
          gray.at<uchar>(y, center.x) -
          std::max(gray.at<uchar>(y - shoulder, center.x), gray.at<uchar>(y + shoulder, center.x));
      if (contrast > best)
      {
        best = contrast;
        row = last = y;
      }
      // Center a flat crest without averaging across separate ridges
      else if (contrast == best && y == last + 1)
        last = y;
    }
    if (row >= 0)
      peaks.push_back({p.x - cx, .5 * (row + last) - p.y});
  }

  // Demand distributed support within half a shoulder of one line
  bool Supports(double slope, double offset, double span, int minimum) const
  {
    double lo = std::numeric_limits<double>::infinity(), hi = -lo;
    int count = 0;
    for (const auto& p : peaks)
      if (std::abs(p.dy - slope * p.x - offset) <= shoulder / 2.)
      {
        lo = std::min(lo, p.x);
        hi = std::max(hi, p.x);
        ++count;
      }
    return count >= minimum && hi - lo >= span;
  }

  double Offset(double slope) const
  {
    std::vector<double> offsets;
    for (const auto& p : peaks)
      offsets.push_back(p.dy - slope * p.x);
    return Median(offsets);
  }
};
} // namespace

cv::Affine3d Rails::StationProjection(const cv::Mat& bgr,
                                      const cv::Affine3d& fromT0,
                                      const Lens& lens)
{
  if (bgr.size() != cv::Size(640, 480) || bgr.type() != CV_8UC3 ||
      !(lens.k(0, 0) > 0 && lens.k(1, 1) > 0))
  {
    m_station.reset();
    return fromT0;
  }
  cv::Mat gray;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  // Average over a patch smaller than a projected rail head
  cv::blur(gray, gray, {5, 3});
  Rail near, far;
  const double cx = lens.k(0, 2);
  // The Station straight extends from J0 through J4. Interpolate the
  // rendered 16 mm rail segments at one rail width (4 mm) per sample.
  // Use the same 75 mm near plane as the rail rasterizer.
  cv::Vec3d pivot{};
  int joints = 0;
  for (size_t i = 0; i + 1 < m_sections.size(); ++i)
  {
    const auto& a = m_sections[i];
    const auto& b = m_sections[i + 1];
    if (a.feature == Feature::Joint)
    {
      if (joints == 2)
        pivot = fromT0 * a.center;
      if (++joints > 4)
        break;
    }
    for (int j = 0; j < 4; ++j)
    {
      const double t = j / 4.;
      const auto center = fromT0 * ((1 - t) * a.center + t * b.center);
      const auto side = fromT0.rotation() * ((1 - t) * a.across + t * b.across) * halfGauge;
      if (center[2] - std::abs(side[2]) < .075)
        continue;
      near.Sample(gray, lens.Project(center + side), cx);
      far.Sample(gray, lens.Project(center - side), cx);
    }
  }

  // Require a majority on the near rail and a quarter-view check on
  // the far rail, with at least one inlier per 10 px of required span
  const double width = bgr.cols;
  const auto supported = [&](double slope, double front, double back)
  {
    return near.Supports(slope, front, width / 2, std::max(32, near.visible / 2 + 1)) &&
           far.Supports(slope, back, width / 4, std::max(16, far.visible / 4));
  };

  // Noise in a fresh fit can cross the search boundary while the same
  // ridges still support the original lines. Validate those lines directly
  // on this exposure. Never accumulate shifts or carry them to a new mount.
  if (m_station && m_station->mount.matrix == fromT0.matrix && m_station->lens.k == lens.k &&
      m_station->lens.d == lens.d && supported(m_station->slope, m_station->front, m_station->back))
    return m_station->projection;
  m_station.reset();

  // Use independent median slopes so the brighter or longer rail cannot
  // dominate. A quarter-frame baseline limits row quantization error.
  auto estimate = [&](const Rail& rail)
  {
    std::vector<double> slopes;
    for (const auto& a : rail.peaks)
      for (const auto& b : rail.peaks)
        if (b.x - a.x >= width / 4)
          slopes.push_back((b.dy - a.dy) / (b.x - a.x));
    return slopes.empty() ? std::numeric_limits<double>::quiet_NaN() : Median(slopes);
  };
  const double frontSlope = estimate(near);
  const double backSlope = estimate(far);
  // Reject conflicting tilts exceeding one shoulder over half a frame
  if (!std::isfinite(frontSlope + backSlope) ||
      std::abs(frontSlope - backSlope) * width / 2 > shoulder)
    return fromT0;
  const double slope = .5 * (frontSlope + backSlope);
  const double front = near.Offset(slope);
  const double back = far.Offset(slope);
  // Allow one shoulder of differential perspective
  if (!supported(slope, front, back) || std::abs(front - back) > shoulder)
    return fromT0;
  const double offset = (front + back) / 2;
  if (std::abs(offset) + std::abs(slope) * std::max(cx, width - cx) > search)
    return fromT0;

  // Apply a single rigid correction about the middle of the surveyed
  // straight. Convert pixel slope to optical roll and the center shift
  // to metres at rail depth. Never feed this back into localization.
  if (pivot[2] < .075)
    return fromT0;
  const double fy = lens.k(1, 1);
  const double angle = std::atan(slope * lens.k(0, 0) / fy);
  const cv::Affine3d roll(cv::Vec3d(0, 0, angle));
  const cv::Vec3d shift(0, (offset + slope * (lens.Project(pivot).x - cx)) * pivot[2] / fy, 0);
  const auto projection = cv::Affine3d(roll.rotation(), pivot + shift - roll * pivot) * fromT0;
  m_station = StationAlignment{fromT0, projection, lens, slope, front, back};
  return projection;
}
} // namespace OASIS::TRAIN
