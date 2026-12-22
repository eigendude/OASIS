/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "vision.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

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
double Median(std::vector<double> a)
{
  auto it = a.begin() + a.size() / 2;
  std::nth_element(a.begin(), it, a.end());
  return *it;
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
} // namespace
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

Peak Vision::Station(double s, const Lens& lens, const cv::Mat& image) const
{
  // Same 3 mm panel samples and +/-20 px stripe search as the registered
  // NoIR detector. Score detail separately after removing each row mean.
  const auto pose = m_scene.Pose(s);
  std::array<std::array<cv::Point, 52>, 26> uv;
  for (int y = 0; y < 26; y++)
    for (int x = 0; x < 52; x++)
      uv[y][x] = lens.Pixel(pose * V((157 - 3 * x) * mm, .016, (118 - 3 * y) * mm));
  auto sample = [&](int dy, int step)
  {
    Moments panel, detail;
    for (int y = 0; y < 26; y++)
    {
      Moments row;
      for (int x = 0; x < 52; x += step)
      {
        auto p = uv[y][x];
        if (p.x >= 0 && p.x < image.cols && p.y >= 20 && p.y < image.rows - 20)
          row.Add(image.at<uchar>(p.y + dy, p.x), m_reference.at<uchar>(y, x));
      }
      panel.Merge(row, false);
      detail.Merge(row, true);
    }
    return std::array<double, 3>{panel.Score(), detail.Score(true), panel.n / (26 * 52)};
  };
  double best = -1;
  int offset = 0;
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
  if (area < .125 || panel < .70 || detail < .50)
    return {};
  return {s, .002 / std::sqrt(area), .5 * (panel + detail), .002, area};
}

Peak Vision::Rear(double s, const Lens& lens, const cv::Mat& nv12) const
{
  // The marked rear wall is 1 mm behind the axle center. Search the
  // calibrated bridge directly, independent of a Station detection.
  const auto pose = m_scene.Pose(s);
  const auto eye = pose.inv() * lens.optical.inv().translation();
  if (eye[0] >= -std::abs(eye[1]))
    return {};
  const int rows = nv12.rows * 2 / 3;
  Moments all, detail;
  for (int j = 0; j < 39; j++)
  {
    Moments row;
    for (int i = 0; i < 15; i++)
    {
      const cv::Point uv = lens.Pixel(pose * V(-mm, (15 - 2 * i) * mm, (118 - 2 * j) * mm));
      if (uv.x < 0 || uv.y < 0 || uv.x >= nv12.cols || uv.y >= rows)
        return {};
      const double red =
          nv12.at<uchar>(uv) + 1.402 * (nv12.at<uchar>(rows + uv.y / 2, uv.x | 1) - 128.);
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

Peak Vision::Panel(double s, const Lens& lens, const cv::Mat& nv12) const
{
  const auto pose = m_scene.Pose(s);
  const V eye = pose.inv() * lens.optical.inv().translation();
  // Interpolate along both visible faces, including end-on views
  const double y = eye[1] > 0 ? .016 : -.016, x = eye[0] > .079 ? .159 : -.001;
  const int rows = nv12.rows * 2 / 3;
  auto pixel = [&](double a, double b, double z) { return lens.Pixel(pose * V(a, b, z)); };
  const P left = pixel(.158 - x, y, .041), corner = pixel(x, y, .041), right = pixel(x, -y, .041);
  const double width = cv::norm(left - corner) + cv::norm(right - corner);
  if (width < 10 || width > 640)
    return {};
  const double share = std::clamp(cv::norm(left - corner) / width, .001, .999);
  const P upL = pixel(.158 - x, y, .120), upC = pixel(x, y, .120), upR = pixel(x, -y, .120);
  // Search a bounded vertical registration residual. Keep the survey
  // and the reported camera transform unchanged.
  auto probe = [&](int dy) -> Peak
  {
    double upper = 0, lower = 0, stripe = 0, outside = 0, ends = 0;
    int supported = 0;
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
      double color[9], light[9];
      int j = 0;
      for (int z : {56, 68, 74, 79, 83, 87, 93, 108, 144})
      {
        const cv::Point p = lo + (hi - lo) * ((z - 41) / 79.) + P(0, dy);
        if (p.x < 0 || p.x >= nv12.cols || p.y < 0 || p.y >= rows)
          return {};
        auto uv = nv12.ptr<uchar>(rows + p.y / 2) + (p.x & ~1);
        // Full range Falcon, studio range Hallway. Evaluate only the
        // projected samples. A green cast is common under room light.
        const double u = uv[0] - 128., v = uv[1] - 128., luma = nv12.at<uchar>(p);
        const double y0 = lens.fisheye ? luma : 1.164 * (luma - 16);
        const double r = y0 + (lens.fisheye ? 1.402 : 1.793) * v;
        const double g = y0 - (lens.fisheye ? .344 : .213) * u - (lens.fisheye ? .714 : .533) * v;
        const double blue = y0 + (lens.fisheye ? 1.772 : 2.112) * u;
        const double gain = width < 25 ? std::clamp(48 / std::max(g, 1.), 1., 1.5) : 1.;
        light[j] = g;
        color[j] =
            Unit((gain * (std::min(r, g) - blue) - 6) / 27) * Unit((gain * (r - .43 * g) + 9) / 18);
        ++j;
      }
      double top = .5 * (color[6] + color[7]);
      if (i < 0 || i == 12)
      {
        ends += top;
        continue;
      }
      double bottom = (color[0] + color[1] + color[2]) / 3;
      double edge = std::min(light[2], light[6]) - std::min({light[3], light[4], light[5]});
      upper += top;
      lower += bottom;
      stripe += edge;
      outside += color[8];
      if (edge > 4 && top > .35 && bottom > .15)
        supported++;
    }
    if (upper < 4 || lower < 2 || stripe < 54 || supported < 4)
      return {};
    double score = (.6 * upper + .4 * lower - .34 * outside) / 12 + .24 * Unit(stripe / (12 * 38)) -
                   .18 * ends;
    // A stripe with yellow extending past both ends is not a bounded body
    if (score < (lens.fisheye ? .59 : .62) || ends > 1.25)
      return {};
    return {s, width > 65 ? .013 : .032, score - .01 * std::abs(dy), 0., supported / 12.};
  };
  auto best = probe(0);
  if (best.score < .8)
    for (int dy : {-6, -3, 3, 6})
    {
      const auto p = probe(dy);
      if (p.score > std::max(.66, best.score))
        best = p;
    }
  return best;
}

Corridor Vision::Occupancy(double s, const Lens& lens, const cv::Mat& depth) const
{
  const auto pose = m_scene.Pose(s);
  const auto from = pose.inv() * lens.optical.inv();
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

void Vision::Measure(OpticalEvent& e, const Lens& lens, const cv::Mat& image)
{
  const bool station = e.source == 1, depth = e.source == 8;
  cv::Mat gray;
  if (station)
    cv::GaussianBlur(image, gray, {5, 5}, 1.2);
  else if (!depth)
    gray = image.rowRange(0, image.rows * 2 / 3);
  std::vector<Peak> candidates;
  auto strip = std::make_shared<Strip>();
  if (depth)
    e.corridor = strip;
  auto evaluate = [&](double s)
  {
    Peak p;
    if (depth)
    {
      auto c = Occupancy(s, lens, image);
      strip->push_back({c.score, c.occlusion, c.coverage});
      if (c.tiles < 5 || c.score < .30)
        return;
      p = {s, .040, c.score, .044, double(c.points)};
    }
    else
    {
      p = station ? Station(s, lens, gray) : Panel(s, lens, image);
      if (e.source == 4 && std::abs(Delta(s, 0, m_scene.Length())) <= .384)
      {
        auto rear = Rear(s, lens, image);
        if (rear.score > p.score)
          p = rear;
      }
    }
    if (p.score > 0)
      candidates.push_back(p);
  };
  // A full independent sweep each exposure makes replay independent of
  // previous predictions. Refine the strongest two disjoint route modes.
  for (double s = station ? -.128 : 0; s < (station ? .384 : m_scene.Length());
       s += station ? .002 : .012)
    evaluate(s);
  for (int i = 0; i < 2 && !candidates.empty(); i++)
  {
    auto better = [](const Peak& a, const Peak& b) { return a.score < b.score; };
    Peak p = *std::max_element(candidates.begin(), candidates.end(), better);
    if (!station && !depth)
    {
      const size_t start = candidates.size();
      for (int j = -5; j <= 5; j++)
        evaluate(p.s + .002 * j);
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
      const V lever = m_scene.world.rotation() * (center - lens.optical.inv().translation());
      cv::Vec<double, 6> jac;
      for (int j = 0; j < 6; j++)
      {
        V unit{};
        unit[j % 3] = 1;
        const V step = m_scene.world.rotation().t() * (j < 3 ? unit : unit.cross(lever)) * .0001;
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
            (p.shared < .18 || (e.source == 2 && p.score > .84 && p.support >= .58)))
          e.peaks[e.count++] = p;
      }
    }
    std::erase_if(
        candidates, [&](auto q)
        { return std::abs(Delta(p.s, q.s, m_scene.Length())) < (station ? .016 : .180); });
  }
  if (!depth)
    Flow(e, lens, gray);
}
void Vision::Flow(OpticalEvent& e, const Lens& lens, const cv::Mat& gray)
{
  if (e.ns <= m_ns)
    return;
  if (!e.count || (e.count == 2 && e.peaks[0].score - e.peaks[1].score < .09))
  {
    m_ns = 0;
    m_old.release();
    return;
  }
  const double s = e.peaks[0].s, dt = (e.ns - m_ns) * 1e-9;
  const auto next = Hull(s, lens);
  if (m_ns && dt < .25 && std::abs(Delta(s, m_s, m_scene.Length())) < .11)
  {
    auto box = cv::boundingRect(m_hull) | cv::boundingRect(next);
    box = (box + cv::Size(96, 96) - cv::Point(48, 48)) & cv::Rect(0, 0, gray.cols, gray.rows);
    if (box.area() > 225 && box.area() < 400000)
    {
      cv::Mat mask = cv::Mat::zeros(box.size(), CV_8U);
      std::vector<cv::Point> points, hull;
      for (cv::Point p : m_hull)
        points.push_back(p - box.tl());
      cv::convexHull(points, hull);
      cv::fillConvexPoly(mask, hull, 255);
      cv::erode(mask, mask, cv::Mat(), {-1, -1}, 2);
      Outline a, b, c;
      cv::goodFeaturesToTrack(m_old(box), a, 55, .015, 3, mask);
      if (a.size() >= 4)
      {
        std::vector<uchar> ok, back;
        std::vector<float> err, discard;
        cv::calcOpticalFlowPyrLK(m_old(box), gray(box), a, b, ok, err, {15, 15}, 3);
        cv::calcOpticalFlowPyrLK(gray(box), m_old(box), b, c, back, discard, {15, 15}, 3);
        P shift = Center(Hull(m_s, lens)) - Center(m_hull);
        P j = (Center(Hull(m_s + .004, lens)) - Center(Hull(m_s - .004, lens))) * (1 / .008);
        const double scale = cv::norm(j);
        std::vector<double> d;
        if (scale > 10)
          for (size_t i = 0; i < a.size(); i++)
          {
            const P step = P(b[i] - a[i]) - shift;
            if (ok[i] && back[i] && err[i] < 24 && cv::norm(a[i] - c[i]) < 1 &&
                std::abs(step.cross(j)) < 2 * scale)
              d.push_back(step.dot(j) / scale);
          }
        if (d.size() >= 4)
        {
          double med = Median(d);
          const int good =
              std::count_if(d.begin(), d.end(), [&](double x) { return std::abs(x - med) < 1.5; });
          const double ds = med / scale;
          if (good >= 4 && good >= d.size() * .55 &&
              std::abs(ds - Delta(s, m_s, m_scene.Length())) < 3 * e.peaks[0].scale)
          {
            e.from = m_ns;
            e.support = good;
            e.speed = ds / dt;
            e.speedScale = std::hypot(1.5 / (scale * dt), .65 * dt / 2);
          }
        }
      }
    }
  }
  m_ns = e.ns;
  m_s = s;
  m_old = gray;
  m_hull = next;
}
} // namespace OASIS::TRAIN
