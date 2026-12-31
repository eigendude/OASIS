/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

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
    if (sight.kind == Sight::Direct)
    {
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
