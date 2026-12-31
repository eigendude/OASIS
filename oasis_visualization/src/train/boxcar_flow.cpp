/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "boxcar_flow.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace OASIS::TRAIN
{
namespace
{
using Point = cv::Point2d;
Point Center(const Vision::Outline& hull)
{
  Point center;
  for (Point p : hull)
    center += p;
  return center / static_cast<double>(hull.size());
}
double Median(std::vector<double> values)
{
  auto mid = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), mid, values.end());
  return *mid;
}
Point MedianShift(const std::vector<std::array<float, 6>>& tracks)
{
  std::vector<double> x, y;
  for (const auto& p : tracks)
  {
    x.push_back(p[2] - p[0]);
    y.push_back(p[3] - p[1]);
  }
  return {Median(x), Median(y)};
}

// The existing train.flow LK settings in native pixels. Reject clipped
// panels and stay inside the two panel outlines to suppress background.
bool Match(const cv::Mat& a,
           const cv::Mat& b,
           Vision::Outline hull,
           Vision::Outline target,
           FlowResult& out)
{
  // A 48 pixel margin accommodates displacement and the local pyramid
  const cv::Rect bounds(0, 0, a.cols, a.rows);
  for (auto* poly : {&hull, &target})
    for (auto p : *poly)
      if (!(p.x >= 0 && p.x < a.cols && p.y >= 0 && p.y < a.rows))
        return false;
  const auto box = cv::boundingRect(hull);
  const cv::Rect roi = cv::Rect(box.x - 48, box.y - 48, box.width + 96, box.height + 96) & bounds;
  std::vector<cv::Point> outline;
  for (auto p : hull)
    outline.push_back(cv::Point(p) - roi.tl());
  std::vector<cv::Point> polygon;
  cv::convexHull(outline, polygon);
  cv::Mat mask = cv::Mat::zeros(roi.size(), CV_8U);
  cv::fillConvexPoly(mask, polygon, 255);
  cv::erode(mask, mask, cv::Mat());
  Vision::Outline end;
  cv::convexHull(target, end);
  Vision::Outline start, moved, back;
  const auto left = a(roi), right = b(roi);
  // Limit corner count and separate seeds by at least three pixels
  cv::goodFeaturesToTrack(left, start, 55, .015, 3, mask);
  if (start.size() < 4)
    return false;
  std::vector<uchar> forward, reverse;
  std::vector<float> error, reverseError;
  cv::calcOpticalFlowPyrLK(left, right, start, moved, forward, error, {15, 15}, 3);
  cv::calcOpticalFlowPyrLK(right, left, moved, back, reverse, reverseError, {15, 15}, 3);
  const cv::Point2f offset(roi.tl());
  for (size_t i = 0; i < start.size(); ++i)
  {
    if (!forward[i] || !reverse[i])
      continue;
    const float round = cv::norm(back[i] - start[i]);
    const auto p = start[i] + offset, q = moved[i] + offset;
    // Below 24 gray levels of patch error and one pixel of round trip
    if (error[i] < 24 && reverseError[i] < 24 && round < 1 &&
        cv::pointPolygonTest(end, q, false) >= 0)
      out.matches.push_back({p.x, p.y, q.x, q.y, error[i], round});
  }
  if (out.matches.size() < 4)
    return false;
  const auto median = MedianShift(out.matches);
  const size_t count = out.matches.size();
  // Require four corners and a strict majority moving within 1.5 px
  std::erase_if(out.matches, [&](const auto& p)
                { return cv::norm(Point(p[2] - p[0], p[3] - p[1]) - median) >= 1.5; });
  if (out.matches.size() < 4 || out.matches.size() < .55 * count)
    return false;
  out.shift = MedianShift(out.matches);
  std::vector<double> residuals;
  for (const auto& p : out.matches)
    residuals.push_back(cv::norm(Point(p[2] - p[0], p[3] - p[1]) - out.shift));
  out.scatter = Median(residuals);
  return true;
}
} // namespace

cv::Mat FlowPixels(std::string_view encoding,
                   int width,
                   int height,
                   size_t stride,
                   const std::vector<uint8_t>& data)
{
  const bool nv12 = encoding == "nv12";
  if ((!nv12 && encoding != "bgr8") || width <= 0 || height <= 0 || width > 8192 || height > 8192 ||
      (nv12 && (width % 2 || height % 2)) || stride < size_t(width) * (nv12 ? 1 : 3) ||
      stride > 65536)
    return {};
  const int rows = nv12 ? height + height / 2 : height;
  if (data.size() != stride * rows)
    return {};
  return cv::Mat(rows, width, nv12 ? CV_8UC1 : CV_8UC3, const_cast<uint8_t*>(data.data()), stride);
}

cv::Mat FlowLuma(const cv::Mat& pixels)
{
  if (pixels.type() == CV_8UC1)
    return pixels.rowRange(0, pixels.rows * 2 / 3);
  cv::Mat gray;
  cv::cvtColor(pixels, gray, cv::COLOR_BGR2GRAY);
  return gray;
}

FlowResult BoxcarFlow::Update(FlowFrame& frame)
{
  FlowResult out;
  auto& e = frame.event;
  e.support = 0;
  e.from = 0;
  e.speed = e.speedScale = 0;
  auto previous = std::move(m_previous);
  Reset();
  const auto& peak = e.peaks[0];
  if (e.ns <= 0 || e.provisional || frame.gray.empty() || frame.gray.type() != CV_8UC1 ||
      !e.count || !(peak.support >= FULL_PANEL && peak.scale > 0 && std::isfinite(peak.s)))
    return out;
  // A runner-up within one tenth of the appearance score is ambiguous
  if (e.count != 1 && e.peaks[1].score >= .9 * peak.score)
  {
    out.status = "ambiguous";
    return out;
  }
  out.located = true;
  out.status = "anchor";
  m_previous = frame;
  if (!previous)
    return out;
  const auto& old = *previous;
  const auto& a = old.event;
  const double s = a.peaks[0].s;
  const Lens& lens = frame.lens;
  // Match the optical history's quarter-second horizon and the original
  // Python flow's 110 mm maximum travel. Do not cross a calibration cut.
  if (e.ns <= a.ns || e.ns - a.ns >= 250000000 || e.source != a.source ||
      frame.generation != old.generation || frame.revision != old.revision ||
      bool(frame.owner) != bool(old.owner) || frame.gray.size() != old.gray.size() ||
      lens.k != old.lens.k || lens.d != old.lens.d || lens.fisheye != old.lens.fisheye ||
      std::abs(Delta(peak.s, s, m_scene.Length())) >= .110)
    return out;
  const auto before = m_projection.Hull(s, old.lens);
  const auto current = m_projection.Hull(s, lens);
  out.camera = Center(current) - Center(before);
  // Central difference over one stud. Below 40 px/m, a one-pixel error
  // would move the car by more than 25 mm.
  out.tangent =
      (Center(m_projection.Hull(s + .004, lens)) - Center(m_projection.Hull(s - .004, lens))) /
      .008;
  const double scale = cv::norm(out.tangent);
  out.status = "projection";
  if (!(scale >= 40) || !cv::checkRange(cv::Mat(current)))
    return out;
  out.status = "corners";
  if (!Match(old.gray, frame.gray, before, m_projection.Hull(peak.s, lens), out))
    return out;
  const auto corrected = out.shift - out.camera;
  const double ds = corrected.dot(out.tangent) / (scale * scale);
  // Reject transverse motion above two pixels and stationary clutter
  // inconsistent with either absolute panel fix (3 to 28 mm gate)
  out.status = "conflict";
  const double dt = double(e.ns - a.ns) * 1e-9;
  if (!(cv::norm(corrected - out.tangent * ds) <= 2 &&
        std::abs(Delta(peak.s, s + ds, m_scene.Length())) <=
            std::clamp(2.5 * peak.scale, .003, .028) &&
        std::abs(ds / dt) < 4))
    return out;
  e.from = a.ns;
  e.speed = ds / dt;
  // Conditional sensitivity floor from train.flow. Pose, codec and timing
  // errors are shared. Never divide the scatter by the number of corners.
  e.speedScale = std::max(.025, std::max(.5, out.scatter) / (scale * dt));
  e.support = static_cast<int>(out.matches.size());
  // Share a single displacement between the position update and velocity.
  // Weight inverse to the combined conditional and shared scales. Limit
  // transport to one fifth of the update. Never reuse a blended anchor.
  const double prev = a.peaks[0].scale + a.peaks[0].shared;
  const double absolute = peak.scale + peak.shared;
  const double relative = e.speedScale * dt + a.peaks[0].shared + peak.shared;
  double w = std::min(.2, absolute / (absolute + prev + relative));
  const double residual = Delta(s + ds, peak.s, m_scene.Length());
  // Maintain Satellite's existing 1 mm and 2% visual influence limits
  if (e.source == 32 && residual != 0)
    w = std::min(w, std::min(.001, .02 * absolute) / std::abs(residual));
  out.position = std::fmod(peak.s + w * residual + m_scene.Length(), m_scene.Length());
  out.weight = w;
  // Three scaled input columns in order [current, previous, LK]. For
  // any correlation matrix R of these errors, R <= 3 I by its trace.
  // The same LK column carries displacement into all three outputs,
  // preserving perfect displacement/speed correlation. These input
  // scales do not bound unknown shutter, codec or calibration bias.
  const cv::Matx33d j((1 - w) * absolute, w * prev, w * relative, 0, 0, relative, 0, 0,
                      relative / dt);
  out.envelope = 3. * (j * j.t());
  out.status = "tracked";
  return out;
}
} // namespace OASIS::TRAIN
