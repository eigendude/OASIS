/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include <algorithm>
#include <array>
#include <optional>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
// Delineate the visible shell only after the two independent stripes have
// identified it. All coordinates are raw 640 x 480 pixel centres, relative
// to the current exposure's primary stripe. No search uses a prior frame.
class StationBody
{
public:
  // The known side locates the paint samples even when a grille breaks
  // the stripe. Measure the paint response under the current RGB lighting.
  StationBody(const cv::Mat& bgr, cv::Rect seed, double stripe) : m_y(cvRound(stripe)), m_seed(seed)
  {
    // The roof cap is within two course pitches above the upper stripe.
    // The housing ends within 1.6 pitches below it. Bound memory traffic.
    const cv::Rect roi(0, m_y - ABOVE, bgr.cols, ABOVE + BELOW);
    cv::Mat blue, red;
    cv::extractChannel(bgr(roi), red, 2);
    cv::extractChannel(bgr(roi), blue, 0);
    // Use the inner half of the face, above the grab handles. Yellow
    // reflects red even under blue light. Suppress checker whites using
    // blue. Retain enough rejection against the violet background even
    // when the roof itself reflects substantial blue light.
    const cv::Rect sample(seed.x + seed.width / 4, ABOVE - 55, seed.width / 2, 12);
    const double r = cv::mean(red(sample))[0], b = cv::mean(blue(sample))[0];
    const double reject = std::clamp(.50 * r / std::max(1., b), .65, .85);
    m_level = r - reject * b;
    cv::addWeighted(red, 1, blue, -reject, 0, m_signal);
    // Average away individual sensor pixels, retaining the narrow rails
    cv::blur(m_signal, m_signal, {5, 3});
  }

  // Return an empty mask on insufficient support, never a predicted box
  cv::Mat Fit() const
  {
    // A shoulder with too little separation from black cannot locate
    // a half-height crossing. Keep the two-course evidence in this case.
    if (m_level < 15)
      return {};
    auto upper = Face(-62, -38);
    auto waist = Face(-49, -12);
    if (!upper || !waist)
      return {};
    // The housing ends rise nearly vertically. Perspective and yaw can
    // change the width, but not by a full course pitch between two bands.
    if (std::abs(upper->first - waist->first) > 32 || std::abs(upper->second - waist->second) > 32)
      return {};
    int left = upper->first, right = upper->second;
    if (right - left < 20 || right - left > 420)
      return {};
    // The portion of a side that overlaps the stripe must dominate.
    // This also rejects a hand with similar colour in front of the print.
    if (left > m_seed.x + m_seed.width / 3 || right < m_seed.x + 2 * m_seed.width / 3)
      return {};
    std::vector<cv::Point> shape;
    Roof(shape, left, right);
    if (shape.empty())
      return {};

    const int bottom = Floor(left, right);
    const auto side = [&](bool east)
    {
      const int direction = east ? 1 : -1;
      const int top = east ? right : left;
      const int middle = east ? waist->second : waist->first;
      const int base =
          std::clamp(middle + std::clamp(2 * (middle - top), -22, 22), 0, m_signal.cols - 1);
      // Slope from the two uninterrupted face bands, limited to one
      // half-pitch. A cropped vertical side must stay on the boundary.
      const int foot = std::clamp(base + std::clamp(base - middle, -18, 18), 0, m_signal.cols - 1);
      std::vector<cv::Point> points{
          {top, m_y - 56}, {middle, m_y - 14}, {base, m_y + 21}, {foot, bottom}};
      if (auto rail =
              Railing(base, direction, bottom, east ? left == 0 : right + 1 == m_signal.cols))
      {
        points.pop_back();
        points.insert(points.end(), rail->begin(), rail->end());
        points.emplace_back(foot, bottom);
      }
      if (!east)
        std::reverse(points.begin(), points.end());
      shape.insert(shape.end(), points.begin(), points.end());
    };
    side(true);
    side(false);
    cv::Mat mask = cv::Mat::zeros(480, 640, CV_8U);
    cv::fillPoly(mask, std::vector<std::vector<cv::Point>>{shape}, 255);
    return mask;
  }

private:
  static constexpr int ABOVE = 135;
  static constexpr int BELOW = 112;
  using Span = std::pair<int, int>;

  // Aggregate a vertical band before finding its boundaries. A missing
  // four-pixel stripe sample no longer moves an entire end of the car.
  std::optional<Span> Face(int a, int b) const
  {
    cv::Mat row;
    cv::reduce(m_signal.rowRange(ABOVE + a, ABOVE + b), row, 0, cv::REDUCE_AVG, CV_32F);
    const float* line = row.ptr<float>();
    const int mid = m_seed.x + m_seed.width / 2;
    const auto edge = [&](int step)
    {
      int last = -1;
      // Permit a dark handle or stud within the yellow face, but never
      // cross more than half a pitch even from the central seed.
      for (int i = mid; i >= 0 && i < row.cols; i += step)
      {
        if (line[i] >= .48 * m_level)
          last = i;
        if (std::abs(i - (last < 0 ? mid : last)) > (last < 0 ? 32 : 20))
          break;
      }
      if (last < 0 || last + step < 0 || last + step >= row.cols)
        return last;
      // Interpolate the crossing before rasterisation
      const double delta = line[last] - line[last + step];
      return cvRound(last + step * (line[last] - .48 * m_level) / std::max(1., delta));
    };
    const int l = edge(-1), r = edge(1);
    if (l < 0 || r <= l)
      return {};
    return Span{l, r};
  }

  void Roof(std::vector<cv::Point>& outline, int left, int right) const
  {
    // Sample every other column. The raised cab is about one quarter
    // of a full side. Split it from the two decks by height so a single
    // bright checker cannot pull up a convex hull across the car.
    std::vector<cv::Point> deck, cap;
    for (int x = left; x <= right; x += 2)
    {
      int count = 0;
      for (int v = -128; v <= -64; ++v)
      {
        count = m_signal.at<uchar>(ABOVE + v, x) > .65 * m_level ? count + 1 : 0;
        if (count == 5)
        {
          int y = v - 4;
          (y < -107 ? cap : deck).emplace_back(x, y + m_y);
          break;
        }
      }
    }
    if (deck.size() < 5)
      return;
    auto median = [](std::vector<cv::Point> v)
    {
      auto half = v.begin() + v.size() / 2;
      std::nth_element(v.begin(), half, v.end(), [](auto a, auto b) { return a.y < b.y; });
      return half->y;
    };
    // A few bright samples beyond the cab can invalidate its whole
    // width. Trim a sparse outer return only when separated by over
    // half a course pitch. Keep internal gaps from the dark fittings.
    if (cap.size() >= 10 && cap.back().x - cap.front().x >= 115)
    {
      const auto isolated = [](auto edge)
      {
        for (int i = 1; i < 5; ++i)
          if (std::abs(edge[i].x - edge[i - 1].x) > 32)
            return i;
        return 0;
      };
      const int leading = isolated(cap.begin());
      const int trailing = isolated(cap.rbegin());
      cap.resize(cap.size() - trailing);
      cap.erase(cap.begin(), cap.begin() + leading);
    }
    const bool raised = cap.size() >= 10 && cap.back().x - cap.front().x < 115;
    const int middle = (left + right) / 2;
    std::vector<cv::Point> west, east;
    for (auto p : deck)
      (p.x < middle ? west : east).push_back(p);
    const int y1 = median(west.size() > 3 ? west : deck);
    const int y2 = median(east.size() > 3 ? east : deck);
    // Outer corner of the visible top plane, inset only where a
    // supported edge occurs inside the face. No cap extrapolation.
    int x1 = std::min(
        middle,
        std::min(
            left + 32,
            std::find_if(deck.begin(), deck.end(), [&](cv::Point p) { return p.y <= y1 + 4; })->x));
    int x2 = std::max(middle,
                      std::max(right - 32, std::find_if(deck.rbegin(), deck.rend(),
                                                        [&](cv::Point p) { return p.y <= y2 + 4; })
                                               ->x));
    // When the cap reaches a cropped side it can hide the outer deck
    // corner. Expand the deck only to the supported cap sample.
    if (raised && left == 0 && cap.front().x < 2)
      x1 = std::min(x1, cap.front().x);
    if (raised && right == m_signal.cols - 1 && cap.back().x >= right - 1)
      x2 = std::max(x2, cap.back().x);
    outline.emplace_back(left, m_y - 68);
    outline.emplace_back(x1, y1);
    if (raised && cap.front().x >= x1 && cap.back().x <= x2)
    {
      const int top = median(cap);
      outline.emplace_back(cap.front().x, y1);
      outline.emplace_back(cap.front().x, top);
      outline.emplace_back(cap.back().x, top);
      outline.emplace_back(cap.back().x, y2);
    }
    outline.emplace_back(x2, y2);
    outline.emplace_back(right, m_y - 68);
  }

  int Floor(int left, int right) const
  {
    // Locate the printed skirt by row support. Wheels are black on
    // black track and cannot supply a reliable visible lower boundary.
    for (int v = 100; v >= 62; --v)
    {
      auto row = m_signal.ptr<uchar>(ABOVE + v);
      int n = 0;
      for (int x = left; x <= right; x += 2)
        n += row[x] > .44 * m_level;
      if (n * 12 > right - left)
        return m_y + v;
    }
    return m_y + 62;
  }

  std::optional<std::vector<cv::Point>> Railing(int base,
                                                int step,
                                                int bottom,
                                                bool oppositeClipped) const
  {
    // Require paint continuously down at least half a course pitch.
    // A horizontal track clip alone cannot extend a side.
    std::vector<cv::Point> points;
    for (int v = 12; v <= 95; v += 2)
    {
      int n = 0, end = 0;
      for (int d = 2; d <= 80; ++d)
      {
        int x = base + d * step;
        if (x < 0 || x >= m_signal.cols)
          break;
        if (m_signal.at<uchar>(ABOVE + v, x) > .50 * m_level)
        {
          end = d;
          ++n;
        }
      }
      if (n >= 4 && end >= 9 && n < 40)
        points.emplace_back(end, v);
    }
    if (points.size() < 16 || points.back().y - points.front().y < 35)
      return {};
    auto outer = [&](size_t start)
    {
      // Median of five neighbouring rows resists single studs
      std::array<int, 5> d{};
      for (size_t j = 0; j < 5; ++j)
        d[j] = points[start + j].x;
      std::sort(d.begin(), d.end());
      return base + d[2] * step;
    };
    size_t first = 0;
    if (oppositeClipped)
    {
      // In a crop, the regular face band can protrude into the first
      // rows. Use the first supported outer rail in the top half.
      for (size_t k = 1; k + 5 <= points.size() / 2 && k + 16 <= points.size() &&
                         points.back().y - points[k].y >= 35;
           ++k)
        if ((outer(k) - outer(first)) * step > 4)
          first = k;
    }
    int x1 = outer(first), x2 = outer(points.size() - 5);
    int y = m_y + points[first].y, end = m_y + points.back().y;
    return std::vector<cv::Point>{
        {base, std::max(y, m_y + 22)}, {x1, y}, {x2, end}, {x2, std::max(bottom, end)}};
  }

  int m_y;
  cv::Rect m_seed;
  double m_level;
  cv::Mat m_signal;
};
} // namespace OASIS::TRAIN
