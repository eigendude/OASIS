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
  cv::Point2d pixel; // Survey projection in the unpainted image
  cv::Point3d point; // Running surface in T0, m
};

struct Rail
{
  int visible{};
  std::vector<Ridge> peaks;

  void Sample(const cv::Mat& gray, const cv::Point2d& p, double cx, const cv::Point3d& xyz)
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
      peaks.push_back({p.x - cx, .5 * (row + last) - p.y, p, xyz});
  }

  // Demand distributed support within half a shoulder of one line
  std::optional<Rails::Line> Support(
      double slope, double offset, double span, int minimum, Rails::RidgeCheck& trace) const
  {
    const Ridge *lo = nullptr, *hi = nullptr;
    int count = 0;
    for (const auto& p : peaks)
      if (std::abs(slope * p.x + offset) <= search &&
          std::abs(p.dy - slope * p.x - offset) <= shoulder / 2.)
      {
        if (!lo || p.x < lo->x)
          lo = &p;
        if (!hi || p.x > hi->x)
          hi = &p;
        ++count;
      }
    trace.inliers = count;
    trace.span = lo && hi ? hi->x - lo->x : 0;
    trace.reason = count < minimum ? "inliers" : trace.span < span ? "span" : "supported";
    if (count < minimum || !lo || !hi || hi->x - lo->x < span)
      return {};
    auto centre = [&](const Ridge& p) { return p.pixel + cv::Point2d(0, offset + slope * p.x); };
    return Rails::Line{{lo->point, hi->point}, {centre(*lo), centre(*hi)}, slope, offset};
  }

  std::optional<Rails::Line> Fit(double width,
                                 double cx,
                                 bool near,
                                 const std::optional<Rails::Line>& prior,
                                 Rails::RidgeCheck& trace) const
  {
    // The car often covers most of the far rail. Require at least
    // one inlier per 10 px and distributed support on either head.
    const double span = width / (near ? 2 : 4);
    const int minimum = near ? std::max(32, visible / 2 + 1) : std::max(16, visible / 4);
    trace = {visible, int(peaks.size()), 0, minimum, 0, span, "baseline"};
    if (prior)
      if (auto held = Support(prior->slope, prior->offset, span, minimum, trace))
        return held;
    // A quarter-frame baseline limits row quantization error.
    std::vector<double> slopes;
    for (const auto& a : peaks)
      for (const auto& b : peaks)
        if (b.x - a.x >= width / 4)
          slopes.push_back((b.dy - a.dy) / (b.x - a.x));
    trace.reason = visible == 0 ? "no_projection" : peaks.empty() ? "contrast" : "baseline";
    if (slopes.empty())
      return {};
    const double slope = Median(slopes);
    std::vector<double> offsets;
    for (const auto& p : peaks)
      offsets.push_back(p.dy - slope * p.x);
    const double offset = Median(offsets);
    // Limit roll to the range measurable over a full frame, but
    // constrain only the observed span. A far head visible on the
    // right need not extrapolate into the search on the left.
    trace.reason = std::abs(offset) > search ? "offset" : "roll";
    if (std::abs(offset) > search || std::abs(slope) * std::max(cx, width - cx) > search)
      return {};
    return Support(slope, offset, span, minimum, trace);
  }
};
} // namespace

Rails::Lines Rails::StationLines(const cv::Mat& bgr,
                                 const cv::Affine3d& fromT0,
                                 const Lens& lens,
                                 const Lines& previous) const
{
  Inspection report;
  return InspectStationLines(bgr, fromT0, lens, previous, report);
}

Rails::Lines Rails::InspectStationLines(const cv::Mat& bgr,
                                        const cv::Affine3d& fromT0,
                                        const Lens& lens,
                                        const Lines& previous,
                                        Inspection& report) const
{
  report = {};
  if (bgr.size() != cv::Size(640, 480) || bgr.type() != CV_8UC3 ||
      !(lens.k(0, 0) > 0 && lens.k(1, 1) > 0))
    return {};
  cv::Mat gray;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  // Average over a patch smaller than a projected rail head
  cv::blur(gray, gray, {5, 3});
  Rail near, far;
  const double cx = lens.k(0, 2);
  // The Station straight extends from J0 through J4. Interpolate the
  // rendered 16 mm rail segments at one rail width (4 mm) per sample.
  // Use the same 75 mm near plane as the rail rasterizer.
  int joints = 0;
  for (size_t i = 0; i + 1 < m_sections.size(); ++i)
  {
    const auto& a = m_sections[i];
    const auto& b = m_sections[i + 1];
    if (a.feature == Feature::Joint)
    {
      if (++joints > 4)
        break;
    }
    for (int j = 0; j < 4; ++j)
    {
      const double t = j / 4.;
      const auto center = (1 - t) * a.center + t * b.center;
      const auto side = ((1 - t) * a.across + t * b.across) * halfGauge;
      const auto front = fromT0 * (center + side);
      const auto back = fromT0 * (center - side);
      if (std::min(front[2], back[2]) < .075)
        continue;
      near.Sample(gray, lens.Project(front), cx, center + side);
      far.Sample(gray, lens.Project(back), cx, center - side);
    }
  }
  Lines out{near.Fit(bgr.cols, cx, true, previous.near, report.near),
            far.Fit(bgr.cols, cx, false, previous.far, report.far)};
  // Do not promote one side of a conflicting pair as a lone rail.
  if (out.near && out.far &&
      (std::abs(out.near->slope - out.far->slope) * bgr.cols / 2 > shoulder ||
       std::abs(out.near->offset - out.far->offset) > shoulder))
    return {{}, {}, true};
  return out;
}
} // namespace OASIS::TRAIN
