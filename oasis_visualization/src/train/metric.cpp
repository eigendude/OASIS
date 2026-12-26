/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "metric.hpp"

#include "localization/camera.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
namespace
{
using V = cv::Vec3d;
using Kind = BackgroundRay::Class;
// Indoor working range. Far reflections and zero are unsampled.
constexpr int MIN_DEPTH_MM = 300;
constexpr int MAX_DEPTH_MM = 4500;
bool Valid(int z)
{
  return z >= MIN_DEPTH_MM && z <= MAX_DEPTH_MM;
}
int Median(std::vector<uint16_t>& v)
{
  auto m = v.begin() + v.size() / 2;
  std::nth_element(v.begin(), m, v.end());
  return *m;
}
int Margin(BackgroundRay b)
{
  return std::max(36, 6 * b.mad);
}
void Check(const cv::Mat& a, cv::Size size)
{
  if (a.type() != CV_16UC1 || a.size() != size || a.empty())
    throw std::invalid_argument("Expected optical grid uint16");
}
} // namespace
BackgroundRay MetricSurvey::Reference(std::span<const uint16_t> samples)
{
  if (samples.empty())
    return {};
  std::vector<uint16_t> v;
  v.reserve(samples.size());
  for (auto z : samples)
    if (Valid(z))
      v.push_back(z);
  // Keep intermittent holes separate from dark backgrounds. With under
  // 15% valid returns a single historical range is not representative.
  if (v.size() * 100 < 15 * samples.size())
    return {0, 0, Kind::Sparse};
  uint16_t z = Median(v);
  for (auto& x : v)
    x = std::abs(int(x) - z);
  uint16_t mad = Median(v);
  return {z, mad, v.size() * 5 >= 3 * samples.size() && mad < 35 ? Kind::Stable : Kind::Variable};
}

DepthSupport MetricSurvey::Classify(const BackgroundRay& b, int expected, int z)
{
  DepthSupport r;
  r.rays = 1;
  // A shell is 32 mm wide. Allow a further two studs for registration
  // and one extra 12 mm slice before declaring a separate occluder.
  const int margin = Margin(b);
  if (b.kind == Kind::Stable && b.z < expected - std::max(60, margin))
    r.hidden = 1;
  else if (!Valid(z))
    r.missing = 1;
  else if (z < expected - 60)
    r.unexpected = 1;
  else if (std::abs(z - expected) >= 48)
    r.inconsistent = 1;
  else if (b.kind == Kind::Sparse)
    r.emerging = 1;
  else if (b.kind != Kind::Stable)
    r.unstable = 1;
  else if (b.z - z > margin)
    r.foreground = 1;
  else
    r.staticMatch = 1;
  return r;
}

MetricSurvey::MetricSurvey(const Scene& scene,
                           const Lens& lens,
                           std::span<const cv::Mat> frames,
                           const cv::Mat& mask,
                           std::span<const cv::Mat> ir)
  : m_length(scene.Length()), m_lens(lens)
{
  if (frames.size() < 5 || frames.size() > 128 || lens.fisheye || !Compatible(lens) ||
      (!ir.empty() && ir.size() != frames.size()))
    throw std::invalid_argument("Invalid metric reference epoch");
  m_size = frames[0].size();
  if (m_size != cv::Size(960, 540) && m_size != cv::Size(512, 424))
    throw std::invalid_argument("Unsupported depth grid");
  for (const auto& a : frames)
    Check(a, m_size);
  for (const auto& a : ir)
    Check(a, m_size);
  if (!mask.empty() && (mask.size() != m_size || mask.type() != CV_8UC1))
    throw std::invalid_argument("Invalid exclusion mask");
  std::vector<BackgroundRay> background;
  background.reserve(m_size.area());
  m_limit.reserve(m_size.area());
  std::vector<cv::Point2f> uv;
  uv.reserve(m_size.area());
  std::vector<uint16_t> samples(frames.size());
  std::vector<cv::Vec2d> intensity(m_size.area());
  for (int y = 0; y < m_size.height; y++)
    for (int x = 0; x < m_size.width; x++)
    {
      uv.emplace_back(x, y);
      for (size_t i = 0; i < frames.size(); i++)
        samples[i] = frames[i].at<uint16_t>(y, x);
      auto b = Reference(samples);
      if (!mask.empty() && mask.at<uchar>(y, x))
        b.kind = Kind::Masked;
      background.push_back(b);
      // Stable pixels need strictly more change than the frozen margin.
      // A sparse ray accepts any valid return. Keep the lower bound signed
      // until after clipping so a large margin cannot wrap around.
      int limit = 0;
      if (b.kind == Kind::Sparse)
        limit = MAX_DEPTH_MM + 1;
      else if (b.kind == Kind::Stable)
        limit = std::max(0, b.z - Margin(b));
      m_limit.push_back(static_cast<uint16_t>(limit));
      if (!ir.empty())
      {
        for (size_t i = 0; i < ir.size(); i++)
          samples[i] = ir[i].at<uint16_t>(y, x);
        int med = Median(samples);
        for (auto& v : samples)
          v = std::abs(int(v) - med);
        intensity[y * m_size.width + x] = {double(med), double(Median(samples))};
      }
    }
  cv::undistortPoints(uv, m_directions, lens.k, lens.d);
  // Sample the actual mesh on a 3 mm lattice, keeping only the nearest
  // surface on each ray. Ignore the open undercarriage and rail bed.
  std::vector<V> cloud;
  int first = 0;
  for (int i = 0; i < scene.faces.rows; i++)
  {
    int count = scene.faces.at<int>(i, 0);
    auto point = [&](int j) { return V(scene.vertices.ptr<double>(first + j)); };
    V a = point(0);
    for (int j = 2; j < count; j++)
    {
      V b = point(j - 1), c = point(j);
      int steps = std::max(
          1, int(std::ceil(std::max({cv::norm(a - b), cv::norm(b - c), cv::norm(a - c)}) / .003)));
      for (int u = 0; u <= steps; u++)
        for (int v = 0; v <= steps - u; v++)
        {
          V p = a + ((b - a) * u + (c - a) * v) / steps;
          if (p[2] > .043 && p[2] < .138)
            cloud.push_back(p);
        }
    }
    first += count;
  }
  // Collapse coincident brick faces to one point per 2 mm voxel
  std::map<std::array<int, 3>, V> voxels;
  for (const auto& p : cloud)
    voxels[{cvRound(p[0] * 500), cvRound(p[1] * 500), cvRound(p[2] * 500)}] = p;
  std::vector<int> depth(m_size.area()), surface(m_size.area()), pixels;
  for (double s = 0; s < m_length; s += .008)
  {
    auto pose = scene.Pose(s);
    V center = pose * V(.079, 0, .073);
    V lever = center - lens.optical.inv().translation();
    V tangent = pose.rotation() * V(1, 0, 0);
    V omega = lever.cross(tangent);
    cv::Vec<double, 6> jac(tangent[0], tangent[1], tangent[2], omega[0], omega[1], omega[2]);
    double variance =
        jac.dot(lens.covariance * jac) + tangent.dot(scene.Covariance(s, true) * tangent);
    Model model{s, center, std::sqrt(std::max(0., variance)), {}};
    pixels.clear();
    for (const auto& [key, p] : voxels)
    {
      auto q = pose * p;
      cv::Point v = lens.Pixel(q);
      if (!cv::Rect({}, m_size).contains(v))
        continue;
      int index = v.y * m_size.width + v.x, z = cvRound((lens.optical * q)[2] * 1000);
      if (!Valid(z))
        continue;
      if (!depth[index])
        pixels.push_back(index);
      if (!depth[index] || depth[index] > z)
      {
        depth[index] = z;
        surface[index] = p[2] > .115 ? 2 : ((p[0] < .005 || p[0] > .153) ? 0 : 1);
      }
    }
    // 144 spatially spread samples bound sweep cost at close range.
    std::sort(pixels.begin(), pixels.end());
    size_t n = std::min<size_t>(144, pixels.size());
    for (size_t j = 0; j < n; j++)
    {
      int i = pixels[j * pixels.size() / n];
      model.rays.push_back({i % m_size.width, i / m_size.width, depth[i], surface[i], background[i],
                            intensity[i][0], intensity[i][1]});
    }
    for (int i : pixels)
      depth[i] = 0;
    m_models.push_back(std::move(model));
  }
}
bool MetricSurvey::Compatible(const Lens& l) const
{
  // One percent radian rotation or 20 mm movement consumes much of
  // the shell tolerance. Rebuild the fixed field after any such change.
  return cv::checkRange(l.optical.matrix) && cv::checkRange(l.k) && cv::checkRange(l.d) &&
         cv::checkRange(l.covariance) && l.k(0, 0) > 0 && l.k(1, 1) > 0 &&
         l.fisheye == m_lens.fisheye && cv::norm(l.k - m_lens.k) < .1 &&
         cv::norm(l.d - m_lens.d) < 1e-5 &&
         cv::norm(l.optical.translation() - m_lens.optical.translation()) < .020 &&
         cv::norm(l.optical.rotation() - m_lens.optical.rotation()) < .014;
}

std::unique_ptr<MetricSurvey> MetricSurvey::Load(const Scene& scene, const std::string& file)
{
  cv::FileStorage ref(file, cv::FileStorage::READ);
  const bool legacy = ref.isOpened() && ref["format"].string() == "oasis.optical.background/1";
  if (!ref.isOpened() || (legacy ? !ref["frame"].empty()
                                 : (ref["format"].string() != "oasis.optical.background/2" ||
                                    ref["frame"].string() != BASE_FRAME)))
    throw std::invalid_argument("Unknown optical background");
  Lens lens;
  cv::Mat mask, cal;
  ref["lens"] >> cal;
  ref["mask"] >> mask;
  if (cal.type() != CV_64FC1 || cal.rows != 1 || cal.cols != 66 || !cv::checkRange(cal) ||
      mask.size() != cv::Size(960, 540) || mask.type() != CV_8UC1)
    throw std::invalid_argument("Expected registered lens and mask");
  const auto* row = cal.ptr<double>();
  lens.k = cv::Matx33d(row);
  std::copy_n(row + 9, 5, lens.d.val);
  lens.optical = cv::Affine3d(cv::Matx44d(row + 14));
  // Version 1 stored the optical transform in J1 but uncertainty in
  // the archived survey axes. Rotate XYZ, angles and their cross terms.
  lens.covariance = LOCALIZATION::Cov(row + 30);
  if (legacy)
  {
    lens.optical = lens.optical * FromLegacyJ1().inv();
    const auto axes = LOCALIZATION::Axes(scene.fromPrint.rotation());
    lens.covariance = axes * lens.covariance * axes.t();
  }
  const auto rotation = lens.optical.rotation();
  // Allow double serialization roundoff in a rigid optical transform
  if (lens.k(0, 0) < 100 || lens.k(1, 1) < 100 || lens.k(2, 2) != 1 || row[26] != 0 ||
      row[27] != 0 || row[28] != 0 || row[29] != 1 ||
      cv::norm(rotation.t() * rotation - cv::Matx33d::eye()) > 1e-6 ||
      cv::determinant(rotation) <= 0 || !ValidCovariance(lens.covariance))
    throw std::invalid_argument("Invalid registered background calibration");
  const auto seq = ref["depth"];
  if (!seq.isSeq() || seq.size() < 5 || seq.size() > 128)
    throw std::invalid_argument("Invalid background sequence");
  std::vector<cv::Mat> frames;
  for (const auto& entry : seq)
    entry >> frames.emplace_back();
  // Release the expanded FileStorage tree before allocating the persistent
  // ray tables. Each frame now owns its decoded pixels.
  ref.release();
  return std::make_unique<MetricSurvey>(scene, lens, frames, mask);
}

DepthScan MetricSurvey::Measure(const cv::Mat& depth, const cv::Mat& ir) const
{
  Check(depth, m_size);
  if (!ir.empty())
    Check(ir, m_size);
  DepthScan result;
  cv::Mat change(m_size, CV_8UC1);
  for (int y = 0; y < m_size.height; y++)
  {
    auto* out = change.ptr<uchar>(y);
    const auto* row = depth.ptr<uint16_t>(y);
    const auto* limit = m_limit.data() + y * m_size.width;
    for (int x = 0; x < m_size.width; x++)
      out[x] = row[x] >= MIN_DEPTH_MM && row[x] < limit[x];
  }
  // Components are unconstrained in world space. Do not project an
  // off-track centroid onto the route just because it is the closest.
  cv::morphologyEx(change, change, cv::MORPH_OPEN,
                   cv::getStructuringElement(cv::MORPH_CROSS, {3, 3}));
  // Keep the same 8-connected labels. Only foreground bounds and counts
  // are used. Avoid accumulating background moments or a stats table for
  // every parallel stripe on noisy frames.
  cv::Mat labels;
  const int n = cv::connectedComponents(change, labels);
  struct Bounds
  {
    int left, top, right, bottom; // Inclusive pixel coordinates
    int count; // Number of pixels with this label
  };
  std::vector<Bounds> bounds(n, {depth.cols, depth.rows, -1, -1, 0});
  for (int y = 0; y < labels.rows; ++y)
  {
    const auto* row = labels.ptr<int>(y);
    for (int x = 0; x < labels.cols; ++x)
    {
      if (!row[x])
        continue;
      auto& b = bounds[row[x]];
      b.left = std::min(b.left, x);
      b.top = std::min(b.top, y);
      b.right = std::max(b.right, x);
      b.bottom = y;
      ++b.count;
    }
  }
  auto camera = m_lens.optical.inv();
  std::vector<double> weights;
  for (int i = 1; i < n; i++)
  {
    const auto& box = bounds[i];
    if (box.count < 12 || box.count > 12000)
      continue;
    V center{}, lo = V::all(10), hi = V::all(-10);
    for (int y = box.top; y <= box.bottom; y++)
      for (int x = box.left; x <= box.right; x++)
      {
        if (labels.at<int>(y, x) != i)
          continue;
        auto uv = m_directions.ptr<cv::Point2f>()[y * m_size.width + x];
        auto p = camera * (V(uv.x, uv.y, 1) * (depth.at<uint16_t>(y, x) * .001));
        center += p;
        for (int j = 0; j < 3; j++)
        {
          lo[j] = std::min(lo[j], p[j]);
          hi[j] = std::max(hi[j], p[j]);
        }
      }
    double length = cv::norm(hi - lo);
    if (length < .052 || length > .34)
      continue;
    result.objects.push_back(center / box.count);
    weights.push_back(std::min(1., box.count / (m_size.width == 512 ? 38. : 100.)) *
                      std::exp(-.5 * std::pow((length - .18) / .102, 2)));
  }
  // Each method keeps a second spatial hypothesis, never two adjacent
  // samples of the same peak. Do not count correlated pixels as trials.
  using Scores = std::array<double, 6>;
  std::vector<Scores> scores;
  std::vector<DepthSupport> evidence;
  scores.reserve(m_models.size());
  evidence.reserve(m_models.size());
  for (const Model& m : m_models)
  {
    double cluster = 0;
    for (size_t i = 0; i < weights.size(); i++)
    {
      V d = m.center - result.objects[i];
      if (d.dot(d) < .0144)
        cluster = std::max(cluster, weights[i] * std::exp(-d.dot(d) / (.062 * .062 * 2)));
    }
    DepthSupport r;
    double mesh = 0, changed = 0, assisted = 0;
    for (const Ray& a : m.rays)
    {
      int z = depth.at<uint16_t>(a.y, a.x);
      auto c = Classify(a.background, a.z, z);
      ++r.rays;
      if (c.hidden)
      {
        ++r.hidden;
        continue;
      }
      if (c.missing)
      {
        ++r.missing;
        continue;
      }
      if (c.unexpected)
      {
        ++r.unexpected;
        continue;
      }
      if (c.inconsistent)
      {
        ++r.inconsistent;
        continue;
      }
      double dz = std::abs(z - a.z), kernel = 1. - dz / 68.;
      mesh += kernel;
      r.staticMatch += c.staticMatch;
      r.unstable += c.unstable;
      if (!c.foreground && !c.emerging)
        continue;
      r.foreground += c.foreground;
      r.emerging += c.emerging;
      ++(a.surface == 2 ? r.roof : a.surface == 1 ? r.side : r.end);
      r.residual += dz * .001;
      changed += kernel * (c.emerging ? .73 : 1.);
      if (!ir.empty() && a.ir > 0)
      {
        int value = ir.at<uint16_t>(a.y, a.x);
        if (value > 0 && value < 65535 && std::abs(value - a.ir) > std::max(400., 6 * a.spread))
        {
          assisted += kernel;
          ++r.infrared;
        }
      }
    }
    r.residual /= std::max(1, r.foreground + r.emerging);
    double whole = std::max(48, r.rays), seen = std::max(48, r.rays - r.hidden - r.unexpected);
    double visible = changed / seen;
    // A cluster can reinforce but cannot replace a changed shell.
    double hybrid = visible * (1 + .65 * cluster);
    scores.push_back(
        {cluster, mesh / whole, changed / whole, visible, hybrid, hybrid + .20 * assisted / seen});
    evidence.push_back(r);
  }
  DepthPair* outputs[] = {&result.cluster, &result.mesh,   &result.changed,
                          &result.visible, &result.hybrid, &result.assisted};
  for (int j = 0; j < 6; j++)
  {
    auto& pair = *outputs[j];
    for (auto* mode : {&pair.first, &pair.rival})
    {
      for (size_t i = 0; i < scores.size(); i++)
      {
        double score = scores[i][j];
        auto& m = m_models[i];
        if (score <= mode->peak.score ||
            (mode == &pair.rival && std::abs(Delta(m.s, pair.first.peak.s, m_length)) < .17))
          continue;
        auto r = evidence[i];
        mode->peak = {m.s, j == 0 ? .048 : .019 + .018 * (1 - std::min(1., score)), score,
                      std::max(.012, m.shared), double(r.foreground + r.emerging)};
        mode->support = r;
      }
    }
  }
  return result;
}
} // namespace OASIS::TRAIN
