/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "cones.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include <opencv2/imgproc.hpp>

namespace OASIS::CONES
{
namespace
{
// Sample the bright end of each channel independently. Use the
// 99th percentile to avoid hot pixels and isolated indicator lights.
// Bound amplification below 24 counts to limit chroma noise.
cv::Vec3f Balance(const cv::Mat& image)
{
  std::array<std::array<int, 256>, 3> histogram{};
  int n = 0;
  for (int y = 0; y < image.rows; y += 8)
  {
    const auto* row = image.ptr<cv::Vec3b>(y);
    for (int x = 0; x < image.cols; x += 8)
    {
      if (row[x] == cv::Vec3b())
        continue;
      for (int c = 0; c < 3; ++c)
        ++histogram[c][row[x][c]];
      ++n;
    }
  }
  cv::Vec3f gain;
  for (int c = 0; c < 3; ++c)
  {
    int high = 255, tail = 0;
    while (high > 24 && (tail += histogram[c][high]) <= n / 100)
      --high;
    // Preserve the camera's own balance in ordinary white light
    gain[c] = std::max(1.f, 208.f / high);
  }
  return gain;
}

// Normalized fractions of the 35 mm miniature. White bands near 1/2
// and 4/5 height straddle an orange stripe. Sample inside the flared
// foot, and beyond the sidewalls but inside the next cone's footprint.
double Match(const cv::Mat& image, int x, int y, double h, double lean, cv::Vec3f balance)
{
  const int width = std::max(1, cvRound(.058 * h));
  const int flank = cvRound(.33 * h);
  const auto row = [&](double f)
  { return image.ptr<cv::Vec3b>(y - cvRound(f * h)) + x + cvRound(f * lean); };
  const auto centre = [&](const auto* p)
  { return (cv::Vec3f(p[-width]) + cv::Vec3f(*p) + cv::Vec3f(p[width])).mul(balance) * (1.f / 3); };
  const auto edge = [&](const auto* p)
  {
    cv::Vec3f v;
    for (int c = 0; c < 3; ++c)
      v[c] = std::max(p[-flank][c], p[flank][c]);
    return v.mul(balance);
  };
  const auto mean = [](cv::Vec3f c) { return (c[0] + c[1] + c[2]) / 3; };
  const auto upper = row(.82), lower = row(.49);
  const auto a = centre(upper), b = centre(lower);
  const auto l = edge(upper), r = edge(lower);
  // Compensate exposure without amplifying sensor black. The bright
  // band reference in the HD streams is about 180 digital counts.
  const auto white = (a + b) * .5f;
  // Dark-on-dark edges become spurious stripes after channel gain.
  // Require actual luminous bands and limit the difference in brightness.
  if (mean(white) < 80 || std::abs(mean(a) - mean(b)) > .4 * mean(white))
    return 0;
  const double gain = 180. / mean(white);
  const double top = mean(a - l) * gain, mid = mean(b - r) * gain;
  // A resolved silhouette must clear both flanks and the background
  // above the tip. Reject the noise floor before testing pigmentation.
  if (top < 12 || mid < 16)
    return 0;
  const double rise = mean(a - centre(row(1.12))) * gain;
  if (rise < 12)
    return 0;
  const auto* bottom = row(.16);
  const auto foot = centre(bottom);
  // Under a shared illuminant the orange pigment absorbs more than
  // either white band. Reject a second peak half a height above the
  // true base, with five percent headroom for video noise.
  if (mean(foot) > 1.05 * mean(white))
    return 0;
  // A colored LED can turn a gray reflection red. Compare green
  // absorption relative to red with the adjacent white pigment.
  // The ratio cancels shared channel gains. Resolved feet should
  // separate from their bands more clearly than subpixel stripes.
  const double loss = white[1] / (white[2] + 1) - foot[1] / (foot[2] + 1);
  if (h >= 13 && (loss < (h >= 22 ? .22 : .095) || white[1] - foot[1] < .12 * white[1] ||
                  (foot[2] - foot[1]) - (white[2] - white[1]) < .07 * white[2]))
    return 0;
  // At 22 pixels the foot spans about twelve pixels. Require the
  // orange absorption on both sides as well as the central sample.
  if (h >= 22)
    for (int side : {-1, 1})
    {
      const auto color = centre(bottom + side * cvRound(.13 * h));
      if (white[1] / (white[2] + 1) - color[1] / (color[2] + 1) < .15)
        return 0;
    }
  const auto stripe = centre(row(.65));
  // A close cone resolves both bands over several scanlines. Test
  // both edges of each band against the gap at three columns. Bright
  // studs in a sleeper can pass the centre test at just one row.
  if (h >= 22)
  {
    // The gap must also contain orange pigment. A dark space
    // between neutral studs can give an excellent correlation
    // through a lighting change without this independent cue.
    const double pigment = white[1] / (white[2] + 1) - stripe[1] / (stripe[2] + 1);
    if (pigment < .12 || stripe[2] < .6 * white[2] ||
        (stripe[2] - stripe[1]) - (white[2] - white[1]) < .08 * white[2])
      return 0;
    const double threshold = .10 * mean(white);
    for (int i : {-1, 0, 1})
    {
      const auto level = [&](double f) { return mean(cv::Vec3f(row(f)[i * width]).mul(balance)); };
      const double gap = level(.65);
      if (std::min({level(.46), level(.52), level(.79), level(.85)}) < gap + threshold)
        return 0;
    }
  }
  const auto red = [](cv::Vec3f c) { return c[2] - c[0]; };
  const double change = red(foot - white) * gain;
  const double local =
      red(foot - (cv::Vec3f(bottom[-flank]) + cv::Vec3f(bottom[flank])).mul(balance) * .5f) * gain;
  const double body = red(white - (l + r) * .5f) * gain;
  const double rings = std::min(mean(a), mean(b)) * gain - mean(stripe) * gain;
  // Yellow bridge guards and warning signs have much stronger green
  // than orange. Compare with the white bands in this same exposure.
  const double orange = (foot[2] - foot[1]) - .82 * (foot[1] - foot[0]);
  if (orange < 0 || white[1] - white[0] > white[2] - white[1] + 22 || change < 10 ||
      red(foot) * gain < 25 || rings < -13)
    return 0;
  // Clip each cue at the contrast of a well exposed feature. One
  // specular highlight must not compensate for a missing silhouette.
  const auto unit = [](double v) { return std::clamp(v, 0., 1.); };
  const double shape = unit(top / 46) + unit(mid / 50) + unit(rise / 42);
  const double color = unit((change - 8) / 39) + unit(local / 45) + unit(body / 18);
  // A resolved dark separator between two bands is more specific
  // than one edge. Allow unresolved stripes only in a repeated row.
  return shape + color + 1.55 * unit((rings + 4) / 26);
}
} // namespace

std::vector<Observation> Detect(const cv::Mat& bgr,
                                const Exposure& s,
                                std::span<const cv::Affine3d> desks)
{
  if (bgr.type() != CV_8UC3 || bgr.empty() || !Valid(s) || s.pose.translation()[2] <= HEIGHT)
    return {};
  const auto balance = Balance(bgr);
  cv::Mat filtered;
  // Reduce sensor noise before channel correction in dim scenes.
  // A three-pixel kernel retains the spacing of the two white bands.
  if (std::max({balance[0], balance[1], balance[2]}) > 1.6f)
    cv::GaussianBlur(bgr, filtered, {3, 3}, .8);
  else
    filtered = bgr;
  const cv::Matx33d rays = s.pose.rotation() * s.k.inv();
  const auto eye = s.pose.translation();
  const auto camera = s.pose.inv();
  const auto up = camera.rotation() * cv::Vec3d(0, 0, HEIGHT);
  std::vector<Observation> peaks;
  for (const auto& desk : desks)
  {
    // Measured Fredrik half spans plus 45 mm to retain edge detections
    // under grazing-angle registration error. T0 defines level Z=0.
    constexpr double X = 1.38430 / 2 + .045, Y = .720725 / 2 + .045;
    const auto local = desk.inv();
    std::vector<cv::Point2f> corners;
    for (double a : {-X, X})
      for (double b : {-Y, Y})
      {
        auto p = s.k * (camera * (desk * cv::Vec3d(a, b, 0)));
        if (p[2] > .1)
          corners.emplace_back(p[0] / p[2], p[1] / p[2]);
      }
    if (corners.empty())
      continue;
    auto bounds = cv::Rect(0, 0, bgr.cols, bgr.rows);
    if (corners.size() == 4)
      bounds &= cv::boundingRect(corners);
    for (int y = bounds.y; y < bounds.br().y; ++y)
    {
      auto ray = rays * cv::Vec3d(bounds.x, y, 1);
      const auto step = rays * cv::Vec3d(1, 0, 0);
      for (int x = bounds.x; x < bounds.br().x; ++x, ray += step)
      {
        if (ray[2] >= 0)
          continue;
        const double depth = -eye[2] / ray[2];
        const double h = ((y - s.k(1, 2)) * up[2] - s.k(1, 1) * up[1]) / (depth + up[2]);
        // Below nine pixels the two white bands merge. Above 80 px
        // these miniature templates no longer model the resolved base.
        if (!(h >= 9 && h <= 80 && y > 1.2 * h))
          continue;
        const auto base = local * (eye + depth * ray);
        if (std::abs(base[0]) > X || std::abs(base[1]) > Y)
          continue;
        const double lean = (s.k(0, 0) * up[0] - (x - s.k(0, 2)) * up[2]) / (depth + up[2]);
        const double margin = .4 * h + 1.2 * std::abs(lean) + 2;
        if (!(x >= margin && x + margin < bgr.cols))
          continue;
        const double score = Match(filtered, x, y, h, lean, balance);
        // Keep weak silhouettes for the row test. One-pixel lateral
        // and two-pixel vertical localization scales include quantization,
        // video blur and the partially visible foot. Model, not metrology.
        if (score > 3.2)
          peaks.push_back({s, {double(x), double(y)}, h, score, {1, 0, 0, 4}});
      }
    }
  }
  std::sort(peaks.begin(), peaks.end(),
            [](const auto& a, const auto& b) { return a.score > b.score; });
  std::vector<Observation> isolated;
  // Suppress duplicate peaks within one base diameter
  for (const auto& p : peaks)
    if (std::none_of(isolated.begin(), isolated.end(),
                     [&](const auto& q)
                     {
                       const auto d = p.base - q.base;
                       return std::hypot(d.x, .65 * d.y) < .54 * p.height;
                     }))
      isolated.push_back(p);
  std::vector<Observation> result;
  for (const auto& p : isolated)
  {
    // For poorly resolved distant prints accept only repeated shapes,
    // within two and a half heights along a row and one third of a height across it.
    const auto adjacent = std::count_if(isolated.begin(), isolated.end(),
                                        [&](const auto& q)
                                        {
                                          return (p.height < 13 || q.score >= 5.1) &&
                                                 std::abs(p.base.x - q.base.x) < 2.5 * p.height &&
                                                 std::abs(p.base.y - q.base.y) < .34 * p.height;
                                        });
    // Resolved bands need no reflected orange tint on the white paint
    if (p.score >= (p.height >= 22 ? 6.4 : 7.0) || (adjacent >= 3 && p.height < 13) ||
        (adjacent >= 2 && p.score >= 5.3))
      result.push_back(p);
  }
  return result;
}

std::vector<Observation> Detector::Measure(const cv::Mat& bgr,
                                           const Exposure& s,
                                           std::span<const cv::Affine3d> desks)
{
  if (bgr.type() != CV_8UC3 || bgr.empty() || !Valid(s) || desks.empty())
    return {};
  auto result = Detect(bgr, s, desks);
  // Short probation, then keep a reference through a lighting cycle.
  // A correlation hit never extends this deadline or teaches a new patch.
  std::erase_if(m_refs,
                [&](const auto& ref)
                {
                  return s.ns <= ref.last ||
                         s.ns - ref.last > (ref.hits >= 3 ? 45000000000LL : 1200000000LL);
                });
  const auto camera = s.pose.inv();
  auto project = [&](const auto& ref)
  {
    const auto p = s.k * (camera * ref.anchor);
    return p[2] > .1 ? cv::Point2d(p[0], p[1]) / p[2] : cv::Point2d(-100, -100);
  };
  const cv::Rect bounds(0, 0, bgr.cols, bgr.rows);
  for (const auto& v : result)
  {
    const int x = cvRound(.34 * v.height), y = cvRound(1.04 * v.height);
    const cv::Rect box(cvRound(v.base.x) - x, cvRound(v.base.y) - y, 2 * x + 1, y + 1);
    if ((box & bounds) != box)
      continue;
    auto it = std::find_if(m_refs.begin(), m_refs.end(),
                           [&](const auto& ref)
                           {
                             const auto d = project(ref) - v.base;
                             return std::hypot(d.x, .65 * d.y) < .54 * v.height;
                           });
    auto fix = Locate({v});
    if (!fix)
      continue;
    if (it == m_refs.end())
    {
      m_refs.push_back({fix->position, {}});
      it = std::prev(m_refs.end());
    }
    auto& ref = *it;
    if (ref.last == s.ns)
      continue;
    ref.last = s.ns;
    ref.hits = std::min(3, ref.hits + 1);
    if (ref.score < v.score)
    {
      ref.anchor = fix->position;
      ref.score = v.score;
      ref.height = v.height;
      cv::cvtColor(bgr(box), ref.patch, cv::COLOR_BGR2GRAY);
    }
  }
  for (const auto& ref : m_refs)
  {
    if (ref.hits < 3 || ref.last == s.ns)
      continue;
    const auto predicted = project(ref);
    const auto top = s.k * (camera * (ref.anchor + cv::Vec3d(0, 0, HEIGHT)));
    if (top[2] <= .1 ||
        !(predicted.x >= 0 && predicted.x < bgr.cols && predicted.y >= 0 && predicted.y < bgr.rows))
      continue;
    const auto h = predicted.y - top[1] / top[2];
    if (!(std::abs(h - ref.height) < .1 * ref.height))
      continue;
    const auto near = [&](cv::Point2d point)
    {
      return std::any_of(result.begin(), result.end(),
                         [&](const auto& v)
                         {
                           const auto d = point - v.base;
                           return std::hypot(d.x, .65 * d.y) < .54 * h;
                         });
    };
    if (near(predicted))
      continue;
    const int radius = std::clamp(cvRound(.17 * h), 2, 4);
    const cv::Rect search(cvRound(predicted.x) - ref.patch.cols / 2 - radius,
                          cvRound(predicted.y) - ref.patch.rows + 1 - radius,
                          ref.patch.cols + 2 * radius, ref.patch.rows + 2 * radius);
    if ((search & bounds) != search)
      continue;
    cv::Mat gray, response;
    cv::cvtColor(bgr(search), gray, cv::COLOR_BGR2GRAY);
    cv::matchTemplate(gray, ref.patch, response, cv::TM_CCOEFF_NORMED);
    double score;
    cv::Point offset;
    cv::minMaxLoc(response, nullptr, &score, nullptr, &offset);
    const cv::Point2d base(search.x + offset.x + ref.patch.cols / 2,
                           search.y + offset.y + ref.patch.rows - 1);
    // Resolved bands contain enough texture to reject a partial match
    const double minimum = h >= 22 ? .90 : .63;
    if (!(score >= minimum) || near(base))
      continue;
    // Require fresh, measurable band contrast even if the background
    // happens to correlate. Allow greater uncertainty in the footprint.
    const auto patch = gray(cv::Rect(offset, ref.patch.size()));
    const auto band = [&](double fraction)
    {
      const auto* r = patch.ptr<uint8_t>(patch.rows - 1 - cvRound(fraction * ref.height));
      const int mid = patch.cols / 2;
      return (r[mid - 1] + r[mid] + r[mid + 1]) / 3. - (r[0] + r[patch.cols - 1]) / 2.;
    };
    if (band(.49) + band(.82) >= 12)
      result.push_back({s, base, h, score, {2.25, 0, 0, 6.25}});
  }
  return result;
}
} // namespace OASIS::CONES
