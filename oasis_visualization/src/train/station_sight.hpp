/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "station_body.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
// Image-only evidence for the Station inset. No connection to the motion,
// occupancy or world-model publishers. Coordinates are raw SD pixel centres.
enum class Sight
{
  Unknown,
  Ambiguous,
  Direct,
  Associated,
  Expired
};

struct StationSight
{
  Sight kind{Sight::Unknown};
  int64_t exposureNs{};
  int64_t observedNs{};
  cv::Rect panel;
  cv::Mat silhouette;
  int columns{};
  double stripeY{};
  double association{};
  bool endOnly{};
};

// Measure the long dark course, its two shoulders, the lower course and
// the roof break. Blue/purple RGB illumination can reverse a hue test.
// Sample short horizontal averages, avoiding vertical blur across stripes.
inline StationSight StationPanel(const cv::Mat& signal, int64_t ns)
{
  StationSight result;
  result.exposureNs = ns;
  struct Column
  {
    int x, y, pitch, level;
  };
  std::vector<Column> hits;
  for (int x = 2; x < 638; x += 4)
  {
    const auto at = [&](int y) { return int(signal.at<uchar>(y, x)); };
    int best = 0;
    Column hit{};
    for (int y = 248; y <= 332; y += 2)
    {
      const int level = std::min({at(y - 31), at(y - 15), at(y + 21), at(y + 35)});
      const int contrast = level - std::max(at(y - 2), at(y + 2));
      if (contrast < 18 || 4 * contrast < level)
        continue;
      for (int pitch = 54; pitch <= 76; pitch += 2)
      {
        const int band = y + pitch;
        const int lower = std::min(at(band - 11), at(band - 19)) - at(band);
        if (lower < 13 || at(band + 36) > level * 3 / 4 || at(y - 50) < level / 2)
          continue;
        const int score = contrast + lower - std::abs(pitch - 64);
        if (score > best)
        {
          best = score;
          hit = {x, y, pitch, level};
        }
      }
    }
    if (best > 0)
      hits.push_back(hit);
  }
  if (hits.size() < 6)
    return result;
  // Cluster by coherence along the slightly sloping course. Reject two
  // disconnected plausible objects instead of spanning the gap.
  std::vector<Column> run, best;
  int second = 0;
  const auto finish = [&]()
  {
    if (run.size() > best.size())
      run.swap(best);
    second = std::max(second, int(run.size()));
    run.clear();
  };
  for (auto hit : hits)
  {
    if (!run.empty() && (hit.x - run.back().x > 65 || std::abs(hit.y - run.back().y) > 8))
      finish();
    run.push_back(hit);
  }
  finish();
  result.columns = int(best.size());
  result.kind = Sight::Ambiguous;
  if (best.size() < 6 || second >= 18 || best.back().x - best.front().x > 405)
    return result;
  const int left = best.front().x, right = best.back().x;
  if (best.size() < 13 && left > 50 && right < 590)
    return result;
  if (int(best.size()) * 12 < right - left)
    return result;
  // The black grille interrupts the lower course at one end. After
  // identification, extend the *upper* course through the grille. Stop
  // at the edge of the bright shoulder, never extrapolate by car length.
  const auto extend = [&](Column edge, int step)
  {
    std::vector<Column> extra;
    int last = edge.x;
    const int initial = edge.y;
    for (int u = edge.x + step;
         u >= 2 && u < 638 && std::abs(u - last) <= 8 && std::abs(edge.y - initial) <= 6; u += step)
    {
      int peak = 0, row = 0, value = 0;
      const auto at = [&](int v) { return int(signal.at<uchar>(v, u)); };
      for (int v = edge.y - 4; v <= edge.y + 4; v++)
      {
        int shoulder = std::min({at(v - 15), at(v - 41), at(v - 22)});
        int c = shoulder - std::max(at(v - 2), at(v + 2));
        // A distant wall/table seam has no bright surface below the course.
        const int below = std::max({at(v + 17), at(v + 31), at(v + 51)});
        if (c >= 18 && 4 * c >= shoulder && c > peak && below > shoulder * .42 &&
            below > at(v) + 10)
        {
          peak = c;
          row = v;
          value = shoulder;
        }
      }
      if (peak)
      {
        last = u;
        edge.y = row;
        extra.push_back({u, row, edge.pitch, value});
      }
    }
    best.insert(best.end(), extra.begin(), extra.end());
  };
  const auto end = best.back();
  extend(best.front(), -4);
  extend(end, 4);
  // Trace only the supported visible body. No unseen axle, magnet, hidden
  // end or world coordinate is inferred from the clipped image.
  std::vector<cv::Point> contour;
  double sum = 0;
  for (auto [x, y, pitch, level] : best)
  {
    int top = y - 49, bottom = y + pitch - 9;
    const auto bright = [&](int v) { return signal.at<uchar>(v, x) > level * .81; };
    for (int v = y - 50; v >= y - 124; v--)
    {
      if (bright(v))
        top = v;
      if (top - v > 13)
        break;
    }
    for (int v = bottom; v <= y + pitch + 27; v++)
      if (bright(v))
        bottom = v;
    // The roof fitting is confined to the middle of a full side.
    // A white checker behind the car can otherwise continue the red run.
    if (right - left > 140 && (x < left || x > right || std::abs(x - (right + left) / 2) > 82))
      top = std::max(top, y - 97);
    contour.emplace_back(x, top);
    contour.emplace_back(x, bottom);
    sum += y;
  }
  std::vector<cv::Point> hull;
  cv::convexHull(contour, hull);
  result.silhouette = cv::Mat::zeros(signal.size(), CV_8U);
  cv::fillConvexPoly(result.silhouette, hull, 255);
  result.panel = cv::boundingRect(hull);
  result.stripeY = sum / best.size();
  result.kind = Sight::Direct;
  result.observedNs = ns;
  return result;
}

// A handrail crosses each border before or after the striped panel. At the
// two ends of the SD view its foreshortening and lean are different. Use
// independent silhouettes at quarter resolution, with the dark space above
// and below the rail in each template. This is image evidence only.
inline cv::Mat EndShape(bool right)
{
  cv::Mat model = cv::Mat::zeros(24, right ? 14 : 20, CV_8U);
  const std::vector<cv::Point> leftView{{11, 3}, {15, 3}, {15, 5}, {5, 20}, {0, 20}, {4, 12}};
  const std::vector<cv::Point> rightView{{5, 4}, {8, 4}, {11, 20}, {6, 20}, {4, 6}};
  cv::fillConvexPoly(model, right ? rightView : leftView, 255);
  cv::blur(model, model, {3, 3});
  return model;
}

// At the image boundary, the oblique end railing may be narrower than
// a quarter-resolution template cell. Check a contrast step from the
// edge into the dark rail aperture, and require an extended upright
// ending above the running rail. A single bright rail stud is too short.
inline cv::Mat StationTip(const cv::Mat& signal, bool right)
{
  const int edge = right ? signal.cols - 1 : 0;
  const int inward = right ? -1 : 1;
  std::vector<cv::Point> contour;
  // The upright occupies the upper part of the existing end search band.
  // Compare against the unoccupied opening one grip width inward.
  for (int y = 300; y < 376; ++y)
  {
    auto row = signal.ptr<uchar>(y);
    int dark = row[edge + inward * 38];
    int extent = 0;
    for (int x = 0; x < 34; ++x)
      if (row[edge + inward * x] > dark + 38)
        extent = x + 1;
    if (extent >= 3 && extent < 33 && row[edge] > dark + 30)
      contour.emplace_back(extent, y);
  }
  // Require two illuminated bands over at least a third of a course
  // pitch. The left end points into view, the right away from it.
  if (contour.size() < 22 || contour.front().y < 305 || contour.front().y > 329 ||
      contour.back().y - contour.front().y < 25 || contour.back().y > 370)
    return {};
  const int start = contour.front().y;
  int wide = 0, narrow = 0;
  for (auto [x, y] : contour)
  {
    if (y < start + 15 && x >= (right ? 6 : 20))
      ++wide;
    if (y >= start + 15 && x >= (right ? 3 : 7))
      ++narrow;
  }
  if (wide < 6 || narrow < 8)
    return {};
  // As in the full template, the grip needs dark space above it.
  // A hand against the aperture can produce the same horizontal
  // step. Test vertical contrast independently at the same border.
  int bright = 0, above = 0;
  for (const auto& point : contour)
    bright += signal.at<uchar>(point.y, edge);
  constexpr int band = 16; // Four cells of the end template
  for (int dy = 1; dy <= band; ++dy)
    above += signal.at<uchar>(start - dy, edge);
  if (bright / int(contour.size()) - above / band < 35)
    return {};
  cv::Mat mask = cv::Mat::zeros(signal.size(), CV_8U);
  std::vector<cv::Point> hull;
  for (auto& p : contour)
    p.x = edge + inward * (p.x - 1);
  contour.emplace_back(edge, contour.back().y);
  contour.emplace_back(edge, start);
  cv::convexHull(contour, hull);
  cv::fillConvexPoly(mask, hull, 255);
  return mask;
}

inline StationSight StationEnd(const cv::Mat& signal, int64_t ns, const StationSight& previous)
{
  static const cv::Mat leftModel = EndShape(false), rightModel = EndShape(true);
  StationSight best;
  best.exposureNs = ns;
  for (bool right : {false, true})
  {
    const cv::Rect roi(right ? 480 : 0, 288, 160, 128);
    cv::Mat small;
    cv::resize(signal(roi), small, {40, 32}, 0, 0, cv::INTER_AREA);
    const cv::Mat& model = right ? rightModel : leftModel;
    double peak = 0;
    cv::Rect region;
    cv::Mat shape;
    bool clipped = false;
    for (int d = 0; d <= (right ? 6 : 12); d += right ? 3 : 4)
    {
      auto part = model.colRange(right ? 0 : d, right ? model.cols - d : model.cols);
      // A cropped rail must actually meet the image boundary.
      const int w = d ? part.cols + 1 : small.cols;
      const int x = right ? small.cols - w : 0;
      cv::Mat response;
      cv::matchTemplate(small.colRange(x, x + w), part, response, cv::TM_CCOEFF_NORMED);
      cv::Point pos;
      double score;
      cv::minMaxLoc(response, nullptr, &score, nullptr, &pos);
      if (!(score >= .70 && score > peak))
        continue;
      pos.x += x;
      const cv::Rect area(pos, part.size());
      const cv::Mat patch = small(area);
      double foreground = cv::mean(patch, part > 175)[0],
             background = cv::mean(patch, part < 25)[0];
      if (foreground - background < 35)
        continue;
      shape = (part > 90) & (patch > (foreground + background) / 2);
      region = area;
      peak = score;
      clipped = !right && d == 12;
    }
    const bool matched = !shape.empty() && cv::countNonZero(shape) >= 16;
    cv::Mat tip;
    if (clipped || !matched)
      tip = StationTip(signal, right);
    if (!matched && tip.empty())
      continue;
    if (best.kind != Sight::Unknown)
    {
      StationSight ambiguous;
      ambiguous.exposureNs = ns;
      ambiguous.kind = Sight::Ambiguous;
      return ambiguous;
    }
    if (!tip.empty())
    {
      best.kind = Sight::Direct;
      best.endOnly = true;
      best.observedNs = ns;
      best.silhouette = std::move(tip);
      best.panel = cv::boundingRect(best.silhouette);
      continue;
    }
    // An isolated tip can persist after departure in compressed images.
    // Show it only on the next exposure after a direct left-hand rail.
    if (clipped && !(previous.endOnly && previous.panel.x < 80 && previous.observedNs < ns &&
                     ns - previous.observedNs <= 135000000))
      continue;
    best.kind = clipped ? Sight::Associated : Sight::Direct;
    best.endOnly = true;
    best.observedNs = clipped ? previous.observedNs : ns;
    best.association = peak;
    best.silhouette = cv::Mat::zeros(signal.size(), CV_8U);
    const cv::Rect rect(roi.tl() + region.tl() * 4, region.size() * 4);
    cv::resize(shape, best.silhouette(rect), rect.size(), 0, 0, cv::INTER_NEAREST);
    best.panel = cv::boundingRect(best.silhouette);
  }
  return best;
}

class StationObserver
{
public:
  // Called once on the unannotated exposure by the single render worker.
  // A short correlation bridge is display-only and can never renew itself.
  StationSight Observe(const cv::Mat& bgr, int64_t ns)
  {
    if (ns <= 0 || ns <= m_last || bgr.size() != cv::Size(640, 480) || bgr.type() != CV_8UC3)
    {
      Clear();
      m_last = ns;
      return {};
    }
    m_last = ns;
    cv::Mat signal;
    cv::extractChannel(bgr, signal, 2);
    cv::blur(signal, signal, {5, 3});
    auto sight = StationPanel(signal, ns);
    if (sight.kind == Sight::Unknown || (sight.kind == Sight::Ambiguous && sight.columns < 6))
    {
      auto end = StationEnd(signal, ns, m_reference);
      if (end.kind != Sight::Unknown)
      {
        if (end.kind != Sight::Direct)
        {
          Clear();
          return end;
        }
        sight = end;
      }
    }
    if (sight.kind == Sight::Direct)
    {
      // Refine the visible perimeter without changing which columns
      // identify the vehicle or where the association patches sample.
      if (!sight.endOnly)
      {
        auto mask = StationBody(bgr, sight.panel, sight.stripeY).Fit();
        if (!mask.empty())
          sight.silhouette = std::move(mask);
      }
      m_reference = sight;
      m_signal = signal;
      return sight;
    }
    if (!m_reference.observedNs)
      return sight;
    if (ns - m_reference.observedNs > 135000000)
    {
      sight.kind = Sight::Expired;
      Clear();
      return sight;
    }
    // Seek both halves independently. A static background, track,
    // disappearing end or similarly coloured hand alone cannot carry a box.
    auto region = m_reference.panel;
    if (region.width < 125 || sight.columns >= 6)
      return sight;
    cv::Point displacement;
    double quality = 1;
    for (int i = 0; i < 2; i++)
    {
      const cv::Rect patch(region.x + region.width * (1 + 4 * i) / 8,
                           cvRound(m_reference.stripeY) - 54, region.width / 4, 100);
      const cv::Rect window =
          (patch + cv::Size(96, 24) - cv::Point(48, 12)) & cv::Rect({}, signal.size());
      cv::Mat response;
      cv::matchTemplate(signal(window), m_signal(patch), response, cv::TM_CCOEFF_NORMED);
      double score;
      cv::Point peak;
      cv::minMaxLoc(response, nullptr, &score, nullptr, &peak);
      const cv::Point delta = peak + window.tl() - patch.tl();
      // A featureless or repeating course cannot locate a moving car.
      cv::rectangle(response, peak - cv::Point(6, 4), peak + cv::Point(6, 4), cv::Scalar(-1),
                    cv::FILLED);
      double runnerUp;
      cv::minMaxLoc(response, nullptr, &runnerUp);
      if (!(score > .86 && score - runnerUp > .025) || (i && cv::norm(delta - displacement) > 3))
        return sight;
      quality = std::min(quality, score);
      displacement = delta;
    }
    sight.kind = Sight::Associated;
    sight.association = quality;
    sight.observedNs = m_reference.observedNs;
    sight.panel = (region + displacement) & cv::Rect({}, signal.size());
    const cv::Matx23d shift(1, 0, displacement.x, 0, 1, displacement.y);
    cv::warpAffine(m_reference.silhouette, sight.silhouette, shift, signal.size(),
                   cv::INTER_NEAREST);
    return sight;
  }

private:
  void Clear()
  {
    m_reference = {};
    m_signal.release();
  }
  StationSight m_reference;
  cv::Mat m_signal;
  int64_t m_last{};
};
} // namespace OASIS::TRAIN
