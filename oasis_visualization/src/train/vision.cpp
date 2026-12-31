/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "vision.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>

#include <opencv2/imgproc.hpp>


namespace OASIS::TRAIN
{
namespace
{
using V = cv::Vec3d;
using P = cv::Point2d;
constexpr double mm = .001;
double Unit(double a)
{
  return std::clamp(a, 0., 1.);
}
P Center(const std::vector<cv::Point2f>& points)
{
  P sum{};
  for (P p : points)
    sum += p;
  return sum * (1. / points.size());
}
// Normalized correlation with row or whole-panel means removed
struct Moments
{
  double n{}, x{}, y{}, xx{}, yy{}, xy{};
  void Add(double a, double b)
  {
    n++;
    x += a;
    y += b;
    xx += a * a;
    yy += b * b;
    xy += a * b;
  }
  void Merge(const Moments& m, bool centered)
  {
    if (!m.n)
      return;
    const double w = centered ? 1. / m.n : 0;
    n += m.n;
    x += m.x;
    y += m.y;
    xx += m.xx - m.x * m.x * w;
    yy += m.yy - m.y * m.y * w;
    xy += m.xy - m.x * m.y * w;
  }
  double Score(bool centered = false) const
  {
    const double w = centered ? 0 : 1. / std::max(1., n);
    return (xy - x * y * w) /
           std::sqrt(std::max(1., xx - x * x * w) * std::max(1., yy - y * y * w));
  }
};
// Match both the stripe across the side and the detail within rows
constexpr double panelMinimum = .70;
constexpr double detailMinimum = .50;

// Each column spans the full side height at 3 mm pitch. The upper
// quartile estimates the lit surface above the black stripe and grille,
// without setting the gain from a specular highlight. Clip brighter
// samples equally in the image and reference. Never amplify a zero.
using Column = std::array<double, 26>;
Column Reflectance(Column samples)
{
  auto sorted = samples;
  auto quartile = sorted.begin() + 3 * sorted.size() / 4;
  std::nth_element(sorted.begin(), quartile, sorted.end());
  const double gain = 1. / std::max(1., *quartile);
  for (double& value : samples)
    value = Unit(value * gain);
  return samples;
}
// One third of the side spans a handle and its neighboring panel
constexpr double tiltCoverage = 1. / 3.;

bool InSearch(const cv::Point& p, const cv::Mat& image)
{
  return p.x >= 0 && p.x < image.cols && p.y >= 20 && p.y < image.rows - 20;
}

// Correlate at a common vertical shift and a linear end-to-end rise
std::array<double, 3> SideScores(const auto& uv,
                                 const cv::Mat& image,
                                 const cv::Mat& reference,
                                 int dy,
                                 int step,
                                 int halfRise,
                                 const std::array<bool, 52>* columns = nullptr)
{
  // Interpolate once per sampled column between the two end offsets
  std::array<int, 52> offsets;
  for (int x = 0; x < 52; x += step)
    offsets[x] = dy + cvRound(halfRise * (2. * x / 51. - 1.));
  Moments panel, detail;
  for (int y = 0; y < 26; y++)
  {
    Moments row;
    for (int x = 0; x < 52; x += step)
    {
      auto p = uv[y][x];
      if (columns ? (*columns)[x] : InSearch(p, image))
        row.Add(image.at<uchar>(p.y + offsets[x], p.x), reference.at<uchar>(y, x));
    }
    panel.Merge(row, false);
    detail.Merge(row, true);
  }
  return std::array<double, 3>{panel.Score(), detail.Score(true), panel.n / (26 * 52)};
}
} // namespace

void RefineStationPeaks(std::span<Peak> candidates, std::span<const int> offsets)
{
  // The vertex of the parabola through three equally spaced scores lies
  // within half a cell of the discrete maximum. Keep the measured score,
  // scale and shared allowance. Never interpolate across a failed cell,
  // a vertical alignment change or a change of the visible panel.
  constexpr double spacing = .002;
  if (candidates.size() != offsets.size())
    return;
  for (size_t i = 1; i + 1 < candidates.size(); ++i)
  {
    const auto& a = candidates[i - 1];
    auto& b = candidates[i];
    const auto& c = candidates[i + 1];
    if (b.score < a.score || b.score < c.score || b.score <= std::min(a.score, c.score) ||
        b.support < FULL_PANEL || a.support != b.support || c.support != b.support ||
        offsets[i - 1] != offsets[i] || offsets[i] != offsets[i + 1] ||
        std::abs(b.s - a.s - spacing) > 1e-12 || std::abs(c.s - b.s - spacing) > 1e-12)
      continue;
    const double left = b.score - a.score, right = b.score - c.score;
    b.s += .5 * spacing * (left - right) / (left + right);
  }
}

P Lens::Pixel(V p) const
{
  const auto q = optical * p;
  if (q[2] < .05)
    return {-10000, -10000};
  const double x = q[0] / q[2], y = q[1] / q[2], r = x * x + y * y;
  if (fisheye)
  {
    const double theta = std::atan(std::sqrt(r)), t = theta * theta;
    const double gain =
        r > 1e-16 ? theta * (1 + t * (d[0] + t * (d[1] + t * (d[2] + t * d[3])))) / std::sqrt(r)
                  : 1;
    return {k(0, 2) + k(0, 0) * x * gain, k(1, 2) + k(1, 1) * y * gain};
  }
  const double a = 1 + r * (d[0] + r * (d[1] + r * d[4]));
  return {k(0, 2) + k(0, 0) * (x * a + 2 * d[2] * x * y + d[3] * (r + 2 * x * x)),
          k(1, 2) + k(1, 1) * (y * a + 2 * d[3] * x * y + d[2] * (r + 2 * y * y))};
}
Vision::Vision(const Scene& scene, const cv::Mat& reference)
  : m_scene(scene), m_reference(reference)
{
}
Vision::Outline Vision::Hull(double s, const Lens& lens) const
{
  const auto pose = m_scene.Pose(s);
  Outline a;
  for (double x : {-.001, .159})
    for (double y : {-.016, .016})
      for (double z : {.041, .120})
        a.emplace_back(lens.Pixel(pose * V(x, y, z)));
  return a;
}

Vision::Sample Vision::At(double s) const
{
  const auto pose = m_scene.Pose(s);
  return {s, pose, pose.inv()};
}

Peak Vision::Station(
    double s, const cv::Mat& image, Alignments& shaded, Alignments& tilted, int& offset) const
{
  // Same 3 mm panel samples and +/-20 px stripe search as the registered
  // NoIR detector. Score detail separately after removing each row mean.
  const auto& uv = m_station.at(s);
  auto sample = [&](int dy, int step) { return SideScores(uv, image, m_reference, dy, step, 0); };
  double best = -1;
  offset = 0;
  for (int d = -20; d <= 20; d += 2)
  {
    double score = sample(d, 8)[0];
    if (score > best)
    {
      best = score;
      offset = d;
    }
  }
  auto [panel, detail, area] = sample(offset, 1);
  if (area >= .125 && panel >= panelMinimum && detail >= detailMinimum)
    return {s, .002 / std::sqrt(area), .5 * (panel + detail), .002, area};

  // A cropped column has no reliable light reference. Require at least
  // the detail threshold on the raw whole side before compensating.
  if (area == 1 && panel >= detailMinimum)
    shaded.emplace_back(s, offset);
  // Require handle coverage, raw stripe contrast and at least half
  // the usual detail correlation before searching another dimension.
  if (area >= tiltCoverage && panel >= detailMinimum && detail >= .5 * detailMinimum)
    tilted.emplace_back(s, offset);
  return {};
}

Peak Vision::TiltedSide(double s, int offset, const cv::Mat& image) const
{
  const auto& uv = m_station.at(s);
  // A clipped side can show different columns in each row. Use the
  // same full-height columns throughout so a crop cannot mimic relief.
  std::array<bool, 52> columns{};
  for (size_t x = 0; x < columns.size(); ++x)
    columns[x] =
        std::all_of(uv.begin(), uv.end(), [&](const auto& row) { return InSearch(row[x], image); });
  if (std::count(columns.begin(), columns.end(), true) < tiltCoverage * columns.size())
    return {};

  Peak best{};
  // Up to one grade (6.4 mm per 128 mm) across a roughly 320 px
  // panel. Keep both ends inside the original +/-20 px search.
  for (int halfRise : {-8, -4, 4, 8})
  {
    const int limit = 20 - std::abs(halfRise);
    // Refine the center within half the rise of the original match
    for (int dy = std::max(-limit, offset - std::abs(halfRise));
         dy <= std::min(limit, offset + std::abs(halfRise)); dy += 2)
    {
      const auto [panel, detail, area] =
          SideScores(uv, image, m_reference, dy, 1, halfRise, &columns);
      // Stronger correlations for the extra search freedom. Carry a
      // shared 6 mm allowance for pitch at the 120 mm roof (0.05 rad)
      // in addition to the usual 2 mm alignment step.
      if (panel >= .85 && detail >= .55 && .5 * (panel + detail) > best.score)
        best = {s, .002 / std::sqrt(area), .5 * (panel + detail), .008, area};
    }
  }
  return best;
}

void Vision::RecoverStation(const cv::Mat& image,
                            const Alignments& shaded,
                            std::vector<Peak>& candidates) const
{
  std::array<Column, 52> reference;
  for (int x = 0; x < 52; ++x)
  {
    Column column;
    for (int y = 0; y < 26; ++y)
      column[y] = m_reference.at<uchar>(y, x);
    reference[x] = Reflectance(column);
  }
  for (const auto& [s, offset] : shaded)
  {
    const auto& uv = m_station.at(s);
    double best = 0;
    // Refine within half the two-pixel search step, keeping the same
    // projection and stripe search bounds. Both tests use one alignment.
    for (int d = std::max(-20, offset - 1); d <= std::min(20, offset + 1); ++d)
    {
      std::array<Moments, 26> rows{};
      for (int x = 0; x < 52; ++x)
      {
        Column column;
        for (int y = 0; y < 26; ++y)
        {
          const auto p = uv[y][x];
          column[y] = image.at<uchar>(p.y + d, p.x);
        }
        const auto values = Reflectance(column);
        for (int y = 0; y < 26; ++y)
          rows[y].Add(values[y], reference[x][y]);
      }
      Moments panel, detail;
      for (const auto& row : rows)
      {
        panel.Merge(row, false);
        detail.Merge(row, true);
      }
      const double whole = panel.Score(), fine = detail.Score(true);
      if (whole >= panelMinimum && fine >= detailMinimum)
        best = std::max(best, .5 * (whole + fine));
    }
    // Keep one extra 2 mm search step as a shared allowance for the
    // shift seen when the illumination changes on a parked side.
    if (best > 0)
      candidates.push_back({s, .002, best, .004, 1.});
  }
}

Peak Vision::Rear(const Sample& sample, const V& eye, const Lens& lens, const cv::Mat& image) const
{
  // The marked rear wall is 1 mm behind the axle center. Search the
  // calibrated bridge directly, independent of a Station detection.
  const double s = sample.s;
  const auto& pose = sample.pose;
  if (eye[0] >= -std::abs(eye[1]))
    return {};
  const bool bgr = image.type() == CV_8UC3;
  const int rows = bgr ? image.rows : image.rows * 2 / 3;
  Moments all, detail;
  for (int j = 0; j < 39; j++)
  {
    Moments row;
    for (int i = 0; i < 15; i++)
    {
      const cv::Point uv = lens.Pixel(pose * V(-mm, (15 - 2 * i) * mm, (118 - 2 * j) * mm));
      if (uv.x < 0 || uv.y < 0 || uv.x >= image.cols || uv.y >= rows)
        return {};
      const double red =
          bgr ? image.at<cv::Vec3b>(uv)[2]
              : image.at<uchar>(uv) + 1.402 * (image.at<uchar>(rows + uv.y / 2, uv.x | 1) - 128.);
      row.Add(red, m_reference.at<uchar>(j, i));
    }
    all.Merge(row, false);
    detail.Merge(row, true);
  }
  const double score = all.Score();
  if (score < .65 || detail.Score(true) < .20)
    return {};
  return {s, .006, score + .25, 0., 1.};
}

Vision::Probes Vision::Stripe(double s, const Lens& lens, const cv::Mat& image) const
{
  Probes probes;
  if (image.type() == CV_8UC3)
  {
    const auto sample = At(s);
    Panel(sample, sample.inverse * lens.optical.inv().translation(), lens, image, &probes);
  }
  return probes;
}

Peak Vision::Panel(const Sample& sample,
                   const V& eye,
                   const Lens& lens,
                   const cv::Mat& image,
                   Probes* probes) const
{
  const double s = sample.s;
  const auto& pose = sample.pose;
  // Interpolate along both visible faces, including end-on views
  const double y = eye[1] > 0 ? .016 : -.016, x = eye[0] > .079 ? .159 : -.001;
  // The mirrored Kinect raster is already BGR. Sample the surveyed pixels
  // directly, without another range conversion or chroma subsampling
  const bool bgr = image.type() == CV_8UC3;
  const int rows = bgr ? image.rows : image.rows * 2 / 3;
  auto pixel = [&](double a, double b, double z) { return lens.Pixel(pose * V(a, b, z)); };
  const P left = pixel(.158 - x, y, .041), corner = pixel(x, y, .041), right = pixel(x, -y, .041);
  const double width = cv::norm(left - corner) + cv::norm(right - corner);
  if (width < 10 || width > 640)
    return {};
  const double share = std::clamp(cv::norm(left - corner) / width, .001, .999);
  const P upL = pixel(.158 - x, y, .120), upC = pixel(x, y, .120), upR = pixel(x, -y, .120);
  // Search a bounded vertical registration residual. Keep the survey
  // and the reported camera transform unchanged.
  auto probe = [&](int dy, Probes* capture = nullptr) -> Peak
  {
    double upper = 0, lower = 0, stripe = 0, outside = 0, ends = 0;
    int supported = 0;
    // Above the existing fine-search width, distinguish a stripe from
    // isolated edges on foreground objects. Keep the appearance score
    // independent so an occlusion cannot move the best pixel match.
    const bool resolved = width > 65;
    int run = 0, span = 0;
    std::array<double, 12> yellowPanel{};
    double yellowEnds = 0;
    // On a resolved near wall each probe spans at least eight pixels.
    // Under green illumination, demand strong contrast across most of
    // the wall and dark surroundings on both sides of the panel.
    const bool near = lens.fisheye && width >= 12 * 8;
    int bands = 0;
    double exterior = 0, interior = 0;
    // Twelve interior columns plus two exterior checks on each end.
    // In limited-range NV12, 128-U is blue deficiency, Y is luma.
    for (int i = -1; i <= 12; ++i)
    {
      double u = .06 + i * .08;
      double a = std::min(u / share, 1.), b = std::max(0., (u - share) / (1 - share));
      P lo = left + (corner - left) * a + (right - corner) * b;
      P hi = upL + (upC - upL) * a + (upR - upC) * b;
      if (i < 0 || i == 12)
      {
        double f = i < 0 ? -.06 : 1.06;
        lo = left + (right - left) * f;
        hi = upL + (upR - upL) * f;
      }
      double color[9], light[9], yellow[9];
      int green = 0;
      int j = 0;
      for (int z : {56, 68, 74, 79, 83, 87, 93, 108, 144})
      {
        const cv::Point p = lo + (hi - lo) * ((z - 41) / 79.) + P(0, dy);
        if (p.x < 0 || p.x >= image.cols || p.y < 0 || p.y >= rows)
          return {};
        double r, g, blue;
        if (bgr)
        {
          const auto pixel = image.at<cv::Vec3b>(p);
          if (capture)
            capture->push_back({p.x, p.y, pixel[0], pixel[1], pixel[2]});
          blue = pixel[0];
          g = pixel[1];
          r = pixel[2];
        }
        else
        {
          auto uv = image.ptr<uchar>(rows + p.y / 2) + (p.x & ~1);
          // Full range Falcon, studio range Hallway. Evaluate only the
          // projected samples. A green cast is common under room light.
          const double u = uv[0] - 128., v = uv[1] - 128., luma = image.at<uchar>(p);
          const double y0 = lens.fisheye ? luma : 1.164 * (luma - 16);
          r = y0 + (lens.fisheye ? 1.402 : 1.793) * v;
          g = y0 - (lens.fisheye ? .344 : .213) * u - (lens.fisheye ? .714 : .533) * v;
          blue = y0 + (lens.fisheye ? 1.772 : 2.112) * u;
        }
        const double gain = width < 25 ? std::clamp(48 / std::max(g, 1.), 1., 1.5) : 1.;
        // Empirical channel separation on the illuminated wall. Ignore
        // clipped red and shadows below the stripe contrast range.
        if (near && g > 36 && g > 1.6 * blue && g > 1.3 * r && r > 3)
          ++green;
        light[j] = g;
        yellow[j] = std::min(r, g) - blue;
        color[j] = Unit((gain * yellow[j] - 6) / 27) * Unit((gain * (r - .43 * g) + 9) / 18);
        ++j;
      }
      double top = .5 * (color[6] + color[7]);
      if (i < 0 || i == 12)
      {
        ends += top;
        yellowEnds = std::max(yellowEnds, .5 * (yellow[6] + yellow[7]));
        exterior += light[7];
        continue;
      }
      double bottom = (color[0] + color[1] + color[2]) / 3;
      const double dark = std::min({light[3], light[4], light[5]});
      const double edge = std::min(light[2], light[6]) - dark;
      // Require three green samples and triple the ordinary edge step,
      // with both lower samples clear of the dark stripe.
      if (near && green >= 3 && edge > 12 && light[7] > 35 && light[0] > 25 && light[1] > 25)
        ++bands;
      interior += light[7];
      upper += top;
      lower += bottom;
      stripe += edge;
      outside += color[8];
      // A blurred stripe can be weak at the inner samples while
      // remaining distinct at 68 and 108 mm. Require both flanks
      // to clear the dark band, up to the strong 12-level step.
      const bool colored = top > .35 && bottom > .15;
      if (resolved && colored && edge > 0 &&
          std::min(light[1], light[7]) - dark >= std::clamp(edge, 4., 12.))
      {
        // Isolated edges cannot extend a stripe through an obstruction.
        // A run touching neither end loses both outer half bins.
        ++run;
        const bool interiorRun = run < i + 1 && i < 11;
        span = std::max(span, interiorRun ? run - 1 : run);
      }
      else
        run = 0;
      if (edge > 4 && colored)
      {
        supported++;
        if (edge > 12)
        {
          const double wall =
              std::min(.5 * (yellow[6] + yellow[7]), (yellow[0] + yellow[1] + yellow[2]) / 3);
          if (wall - yellow[8] >= 27)
            yellowPanel[i] = wall;
        }
      }
      // Exact upper bound with the unvisited columns. Never prune a
      // possible measurement based on a prior track estimate.
      const int remaining = 11 - i;
      if (supported + remaining < 4 && (!near || bands + remaining < 9))
        return {};
    }
    // Require three quarters of the projected columns. Two exterior
    // samples must average below 84% of the twelve interior samples.
    // Keep this fallback below the strongest calibrated end templates.
    if (bands >= 9 && exterior < .14 * interior && (upper < 4 || lower < 2))
      return {s, .013, .66 + .016 * bands - .01 * std::abs(dy), 0., bands / 12.};
    if (upper < 4 || lower < 2 || stripe < 54 || supported < 4)
      return {};
    double score = (.6 * upper + .4 * lower - .34 * outside) / 12 + .24 * Unit(stripe / (12 * 38)) -
                   .18 * ends;
    auto stripePeak = [&](double quality, int columns)
    {
      // Cap appearance support by the longest resolved stripe
      if (resolved)
        columns = std::min(span, columns);
      const double support = columns / 12.;
      // An unknown offset along the hidden length of a 160 mm body
      // persists across exposures. Use the uniform interval scale
      // and combine with projection allowances in Measure.
      // Crossing the identity threshold does not reveal the missing
      // ends of a resolved stripe. Coarse probes lack a span estimate.
      const double hidden =
          resolved || support < FULL_PANEL ? .160 * (1. - support) / std::sqrt(12.) : 0.;
      return Peak{s, resolved ? .013 : .032, quality, hidden, support};
    };
    // Warm room light can saturate the normalized color score on the
    // background. On a resolved wall, require a full color ramp (27 levels)
    // above both ends and the roof, plus a strong band in 9 of 12 columns.
    if (ends > 1.25 && width >= 36)
    {
      const auto columns = std::count_if(yellowPanel.begin(), yellowPanel.end(),
                                         [&](double y) { return y - yellowEnds >= 27; });
      if (columns >= 9)
        return stripePeak(.66 + .016 * columns - .01 * std::abs(dy), columns);
    }
    // A stripe with yellow extending past both ends is not a bounded body
    if (score < (lens.fisheye ? .59 : .62) || ends > 1.25)
      return {};
    return stripePeak(score - .01 * std::abs(dy), supported);
  };
  int shift = 0;
  auto best = probe(0);
  if (best.score < .8)
    for (int dy : {-6, -3, 3, 6})
    {
      const auto p = probe(dy);
      if (p.score > std::max(.66, best.score))
      {
        best = p;
        shift = dy;
      }
    }
  if (probes && best.score > 0)
    probe(shift, probes);
  return best;
}

Corridor Vision::Occupancy(double s, const Lens& lens, const cv::Mat& depth) const
{
  return Occupancy(At(s), lens.optical.inv(), lens, depth);
}

Corridor Vision::Occupancy(const Sample& sample,
                           const cv::Affine3d& camera,
                           const Lens& lens,
                           const cv::Mat& depth) const
{
  const auto& pose = sample.pose;
  const auto from = sample.inverse * camera;
  // Sample a grid through both walls of the chord-aligned
  // envelope. Unproject optical Z, avoiding any interpolation of holes.
  int bits = 0, front = 0, valid = 0, n = 0;
  for (int i = 0; i < 8; ++i)
    for (int j = 0; j < 6; ++j)
      for (int sign : {-1, 1})
      {
        V local((9 + 20 * i) * mm, sign * .016, (45 + 14 * j) * mm);
        const V q = pose * local;
        cv::Point p = lens.Pixel(q);
        if (!cv::Rect(0, 0, depth.cols, depth.rows).contains(p))
          continue;
        const double z = depth.at<uint16_t>(p) * mm;
        if (z <= 0)
          continue;
        valid++;
        const V body = from * V((p.x - lens.k(0, 2)) * z / lens.k(0, 0),
                                (p.y - lens.k(1, 2)) * z / lens.k(1, 1), z);
        // Mixed-pixel margin around nominal 32 mm walls. A 90 mm closer
        // return uses the existing surveyed renderer foreground criterion.
        if (z < (lens.optical * q)[2] - .090)
          front++;
        if (std::abs(body[1]) < .044 && body[0] > -.024 && body[0] < .184 && body[2] > .034 &&
            body[2] < .145)
        {
          bits |= 1 << i;
          n++;
        }
      }
  int run = 0, longest = 0;
  for (int i = 0; i < 8; i++)
  {
    run = bits & (1 << i) ? run + 1 : 0;
    longest = std::max(run, longest);
  }
  const double occ = front / double(std::max(1, valid));
  return {n, longest, occ, valid / 96., n / 96. * longest / 8 * (1 - occ)};
}

void Vision::Measure(OpticalEvent& e, const Lens& lens, const cv::Mat& image, bool volume)
{
  const bool station = e.source == 1, depth = e.source == 8;
  cv::Mat gray;
  if (station)
    cv::GaussianBlur(image, gray, {5, 5}, 1.2);

  // Reuse only the integer sample grid, and only for the same pose
  // and lens. A new Station registration moves every panel sample.
  if (station && (m_station.empty() || lens.optical.matrix != m_fixed.optical.matrix ||
                  lens.k != m_fixed.k || lens.d != m_fixed.d))
  {
    std::map<double, PanelGrid> grid;
    for (double s = -.128; s < .384; s += .002)
    {
      const auto pose = m_scene.Pose(s);
      auto& uv = grid[s];
      for (int y = 0; y < 26; y++)
        for (int x = 0; x < 52; x++)
          uv[y][x] = lens.Pixel(pose * V((157 - 3 * x) * mm, .016, (118 - 3 * y) * mm));
    }
    m_fixed = lens;
    m_station.swap(grid);
  }
  std::vector<Peak> candidates;
  std::shared_ptr<Strip> strip;
  if (depth)
  {
    strip = std::make_shared<Strip>();
    strip->reserve(static_cast<size_t>(std::ceil(m_scene.Length() / .012)));
    e.corridor = strip;
  }
  // Only the survey is fixed. Recompute the optical transform for each
  // exposure even when the image has the same resolution and distortion.
  const auto camera = lens.optical.inv();
  auto evaluate = [&](const Sample& sample)
  {
    const double s = sample.s;
    Peak p;
    if (depth)
    {
      auto c = Occupancy(sample, camera, lens, image);
      strip->push_back({c.score, c.occlusion, c.coverage});
      if (!volume || c.tiles < 5 || c.score < .30)
        return;
      p = {s, .040, c.score, .044, double(c.points)};
    }
    else
    {
      const auto eye = sample.inverse * camera.translation();
      p = Panel(sample, eye, lens, image);
      if (e.source == 4 && std::abs(Delta(s, 0, m_scene.Length())) <= .384)
      {
        auto rear = Rear(sample, eye, lens, image);
        if (rear.score > p.score)
          p = rear;
      }
    }
    if (p.score > 0)
      candidates.push_back(p);
  };
  // A full independent sweep each exposure makes replay independent of
  // previous predictions. Refine the strongest two disjoint route modes.
  if (station)
  {
    Alignments shaded, tilted;
    std::vector<int> offsets;
    for (const auto& entry : m_station)
    {
      int dy;
      auto p = Station(entry.first, gray, shaded, tilted, dy);
      if (p.score > 0)
      {
        candidates.push_back(p);
        offsets.push_back(dy);
      }
    }
    RefineStationPeaks(candidates, offsets);
    // Preserve all ordinary peaks and their ordering, including partials
    if (candidates.empty() && !shaded.empty())
      RecoverStation(gray, shaded, candidates);
    // A clipped edge can mimic a short match even with the true panel
    // in view. Keep the ordinary path for any independently usable fix.
    if (std::none_of(candidates.begin(), candidates.end(),
                     [](const Peak& p) { return p.support >= FULL_PANEL; }))
    {
      std::vector<Peak> recovered;
      for (const auto& [s, offset] : tilted)
      {
        auto p = TiltedSide(s, offset, gray);
        if (p.score > 0)
          recovered.push_back(p);
      }
      if (!recovered.empty())
        candidates.swap(recovered);
    }
  }
  else
  {
    // Reuse the same 12 mm survey samples for the color and depth scans
    if (m_sweep.empty())
    {
      std::vector<Sample> sweep;
      sweep.reserve(static_cast<size_t>(std::ceil(m_scene.Length() / .012)));
      for (double s = 0; s < m_scene.Length(); s += .012)
        sweep.push_back(At(s));
      m_sweep.swap(sweep);
    }
    for (const auto& sample : m_sweep)
      evaluate(sample);
  }
  for (int i = 0; i < 2 && !candidates.empty(); i++)
  {
    auto better = [](const Peak& a, const Peak& b) { return a.score < b.score; };
    Peak p = *std::max_element(candidates.begin(), candidates.end(), better);
    if (!station && !depth)
    {
      const size_t start = candidates.size();
      for (int j = -5; j <= 5; j++)
        evaluate(At(p.s + .002 * j));
      if (candidates.size() > start)
        p = *std::max_element(candidates.begin() + start, candidates.end(), better);
    }
    // Position sensitivity of the projected center to one stud of travel
    const double pixels = cv::norm(Center(Hull(p.s + .004, lens)) - Center(Hull(p.s - .004, lens)));
    // Project fixed-axis camera errors onto the observed tangent.
    // The rotational derivative uses the lever arm from lens to body.
    const P tangent =
        (Center(Hull(p.s + .004, lens)) - Center(Hull(p.s - .004, lens))) * (1 / .008);
    if (pixels > .04)
    {
      const V center = m_scene.Pose(p.s) * V(.079, 0, .08);
      const V lever = center - camera.translation();
      cv::Vec<double, 6> jac;
      for (int j = 0; j < 6; j++)
      {
        V unit{};
        unit[j % 3] = 1;
        const V step = (j < 3 ? unit : unit.cross(lever)) * .0001;
        jac[j] = (lens.Pixel(center + step) - lens.Pixel(center - step)).dot(tangent) /
                 (.0002 * tangent.dot(tangent));
      }
      double variance = jac.dot(lens.covariance * jac);
      if (variance >= 0)
      {
        p.shared += std::sqrt(variance);
        // Steep views of the far straight have large shared survey
        // leverage even on a wide, fully resolved stripe. Preserve it.
        if (p.shared < .36 &&
            (p.shared < .18 || (!station && !depth && p.score > .84 && p.support >= FULL_PANEL)))
          e.peaks[e.count++] = p;
      }
    }
    std::erase_if(
        candidates, [&](auto q)
        { return std::abs(Delta(p.s, q.s, m_scene.Length())) < (station ? .016 : .180); });
  }
}
} // namespace OASIS::TRAIN
