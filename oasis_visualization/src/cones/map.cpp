/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "cones.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <queue>
#include <set>
#include <tuple>

namespace OASIS::CONES
{
namespace
{
using V = cv::Vec3d;
using M = cv::Matx33d;

// Bridge several misses at the nominal 5 Hz. Apply to source stamps,
// never to a repeated publication, timer tick or image receipt.
constexpr int64_t TIMEOUT = 1200000000;

V Ray(const Observation& v)
{
  return cv::normalize(v.source.pose.rotation() * (v.source.k.inv() * V(v.base.x, v.base.y, 1)));
}

std::optional<V> Intersect(const std::vector<Observation>& views)
{
  if (views.size() == 1)
  {
    const V ray = Ray(views.front()), eye = views.front().source.pose.translation();
    // Avoid nearly horizontal rays with unbounded tabletop range
    if (ray[2] >= -.025 || eye[2] <= 0)
      return {};
    return eye - ray * (eye[2] / ray[2]);
  }
  M normal{};
  V rhs{};
  for (const auto& v : views)
  {
    const V ray = Ray(v);
    const M plane = M::eye() - ray * ray.t();
    normal += plane;
    rhs += plane * v.source.pose.translation();
  }
  // The smallest eigenvalue for two rays is 1-|cos(angle)|.
  // Require at least about 12 degrees of parallax.
  V values;
  if (!cv::eigen(normal, values) || values[2] < .02)
    return {};
  const V pos = normal.inv() * rhs;
  for (const auto& v : views)
    if (Ray(v).dot(pos - v.source.pose.translation()) <= 0)
      return {};
  return pos;
}

double Residual(const Observation& v, V p, double vertical = 1.)
{
  const auto uv = v.source.k * (v.source.pose.inv() * p);
  if (uv[2] <= 0)
    return INFINITY;
  const auto delta = cv::Point2d(uv[0], uv[1]) / uv[2] - v.base;
  return std::hypot(delta.x, vertical * delta.y);
}

template<int N>
bool Positive(const cv::Matx<double, N, N>& c)
{
  cv::Vec<double, N> e;
  // Relative tolerance for serialization and roundoff
  const double tol = cv::norm(c) * 1e-10;
  return cv::checkRange(c) && cv::norm(c - c.t()) <= tol && cv::eigen(c, e) && e[N - 1] >= -tol &&
         e[0] > 0;
}

bool ValidObservation(const Observation& v)
{
  return Valid(v.source) && std::isfinite(v.base.x) && std::isfinite(v.base.y) && v.height > 0 &&
         std::isfinite(v.height) && std::isfinite(v.score) && Positive(v.noise);
}
} // namespace

bool Valid(const Exposure& s)
{
  const auto r = s.pose.rotation();
  return s.ns > 0 && !s.camera.empty() && !s.frame.empty() && cv::checkRange(s.k) &&
         s.k(0, 0) > 0 && s.k(1, 1) > 0 && s.k(2, 2) == 1 && cv::checkRange(s.pose.matrix) &&
         cv::norm(r.t() * r - M::eye()) < 1e-6 && cv::determinant(r) > 0 && Positive(s.covariance);
}

std::optional<V> Intersection(const std::vector<Observation>& views)
{
  if (views.empty())
    return {};
  return Intersect(views);
}

std::vector<Observation> Map::Confirmed(int64_t now)
{
  std::erase_if(m_tracks, [&](const auto& t) { return now - t.last > TIMEOUT; });
  std::vector<Observation> result;
  for (const auto& t : m_tracks)
    if (t.last <= now && t.hits >= 3)
      result.push_back(t.sample);
  return result;
}

std::optional<Fix> Locate(std::vector<Observation> views)
{
  if (views.empty())
    return {};
  std::set<std::string> names;
  for (const auto& v : views)
    if (!ValidObservation(v) || !names.insert(v.source.camera).second)
      return {};
  const auto centre = Intersect(views);
  if (!centre || !cv::checkRange(*centre))
    return {};
  Fix fix;
  fix.position = *centre;
  if (views.size() == 1)
  {
    const V ray = Ray(views.front());
    fix.support = ray / ray[2];
  }
  for (auto& v : views)
  {
    const auto original = v;
    cv::Matx<double, 3, 6> originalPose;
    cv::Matx<double, 3, 2> originalPixel;
    // Symmetric differences in T0 translation (m), extrinsic rotation
    // (rad), and pixels. Perturb each coordinate about the actual solve.
    for (int j = 0; j < 8; ++j)
    {
      const double step = j < 6 ? 1.e-6 : 1.e-3;
      auto solve = [&](double d)
      {
        v = original;
        if (j < 3)
        {
          V p = v.source.pose.translation();
          p[j] += d;
          v.source.pose.translation(p);
        }
        else if (j < 6)
        {
          V a{};
          a[j - 3] = d;
          v.source.pose.rotation(cv::Affine3d(a).rotation() * v.source.pose.rotation());
        }
        else
          (j == 6 ? v.base.x : v.base.y) += d;
        return Intersect(views);
      };
      const auto hi = solve(step), lo = solve(-step);
      v = original;
      if (!hi || !lo)
        return {};
      const V delta = (*hi - *lo) / (2 * step);
      for (int row = 0; row < 3; ++row)
        if (j < 6)
          originalPose(row, j) = delta[row];
        else
          originalPixel(row, j - 6) = delta[row];
    }
    v.poseJacobian = originalPose;
    v.pixelJacobian = originalPixel;
    fix.pixel += v.pixelJacobian * v.noise * v.pixelJacobian.t();
    // Unknown inter-camera correlation from shared landmarks. For
    // any vector, squared norm of a sum <= N times sum of squares.
    fix.covariance +=
        double(views.size()) * (v.poseJacobian * v.source.covariance * v.poseJacobian.t());
  }
  fix.covariance += fix.pixel;
  fix.views = std::move(views);
  return fix;
}

void Map::Update(const std::string& camera, int64_t ns, std::vector<Observation> observed)
{
  auto latest = std::find_if(m_latest.begin(), m_latest.end(),
                             [&](const auto& p) { return p.first == camera; });
  if (ns <= 0 || (latest != m_latest.end() && latest->second >= ns))
    return;
  if (latest == m_latest.end())
    m_latest.emplace_back(camera, ns);
  else
    latest->second = ns;
  std::erase_if(observed,
                [&](const auto& v)
                {
                  return v.source.ns != ns || v.source.camera != camera || !ValidObservation(v) ||
                         !Intersect({v});
                });
  std::vector<std::tuple<double, size_t, size_t>> edges;
  for (size_t i = 0; i < m_tracks.size(); ++i)
  {
    auto& t = m_tracks[i];
    if (t.sample.source.camera != camera || ns - t.last > TIMEOUT)
      continue;
    ++t.misses;
    const auto anchor = Intersect({t.sample});
    for (size_t j = 0; j < observed.size(); ++j)
    {
      const auto& v = observed[j];
      // Use the same footprint as peak suppression. Alternating
      // between a stripe and the base must not start a second track.
      const double distance = Residual(v, *anchor, .65);
      if (distance < .54 * v.height)
        edges.emplace_back(distance, i, j);
    }
  }
  std::sort(edges.begin(), edges.end());
  std::set<size_t> assigned;
  for (auto [cost, i, j] : edges)
  {
    auto& t = m_tracks[i];
    if (t.last == ns || assigned.contains(j))
      continue;
    t = {observed[j], t.id, ns, std::min(3, t.hits + 1), 0};
    assigned.insert(j);
  }
  std::erase_if(m_tracks, [&](const auto& t) { return ns - t.last > TIMEOUT || t.misses >= 4; });
  for (size_t j = 0; j < observed.size(); ++j)
    if (!assigned.contains(j))
      m_tracks.push_back({observed[j], m_next++, ns, 1, 0});
}

std::vector<Fix> Map::At(int64_t now)
{
  std::erase_if(m_tracks, [&](const auto& t) { return now - t.last > TIMEOUT; });
  using Group = std::vector<Observation>;
  std::vector<Group> groups;
  std::vector<uint64_t> ids;
  for (auto& t : m_tracks)
    if (t.last <= now && t.hits >= 3)
    {
      groups.push_back({t.sample});
      ids.push_back(t.id);
    }
  // Resolve nearest compatible rays first. Never allow one view to
  // vote twice, even via a transitive match to a neighbouring cone.
  // Score a pair once. Merging changes only the edges incident on
  // that group. Discard retired edges by checking the two group sizes.
  using Edge = std::tuple<double, size_t, size_t, size_t, size_t>;
  std::priority_queue<Edge, std::vector<Edge>, std::greater<>> edges;
  // Count alternatives on the original rays, before greedy merging can
  // hide a competing base. A third distinct eye alone is unambiguous.
  using Candidate = std::pair<double, size_t>;
  std::map<std::pair<size_t, std::string>, std::vector<Candidate>> partners;
  std::vector<Competition> competition(groups.size());
  const auto consider = [&](size_t i, size_t j)
  {
    if (i == j || groups[i].empty() || groups[j].empty())
      return;
    if (i < j)
      std::swap(i, j);
    for (const auto& v : groups[j])
      for (const auto& q : groups[i])
        if (v.source.camera == q.source.camera)
          return;
    Group pair = groups[i];
    pair.insert(pair.end(), groups[j].begin(), groups[j].end());
    const auto point = Intersect(pair);
    // Reject a floating solution or a disagreement wider than half
    // the cone height. These are association gates, not error bounds.
    if (!point || std::abs((*point)[2]) > .018)
      return;
    double cost = std::abs((*point)[2]) / HEIGHT;
    for (const auto& v : pair)
    {
      const double r = Residual(v, *point) / v.height;
      if (r > .45)
        return;
      cost += r;
    }
    if (pair.size() == 2)
    {
      partners[{i, groups[j].front().source.camera}].emplace_back(cost, j);
      partners[{j, groups[i].front().source.camera}].emplace_back(cost, i);
    }
    edges.emplace(cost, i, j, groups[i].size(), groups[j].size());
  };
  for (size_t i = 0; i < groups.size(); ++i)
    for (size_t j = 0; j < i; ++j)
      consider(i, j);

  for (auto& [key, candidates] : partners)
  {
    if (candidates.size() < 2)
      continue;
    std::sort(candidates.begin(), candidates.end());
    const auto i = key.first;
    const auto [best, first] = candidates.front();
    competition[i] = std::max(competition[i], Competition::Multiple);
    for (auto [cost, j] : candidates)
    {
      competition[j] = std::max(competition[j], Competition::Multiple);
      // The residual part of the cost is in projected cone heights.
      // Compare the gap with one pixel in each eye, holding Z fixed.
      // This is a diagnostic scale, not an assignment probability.
      const double pixel = 1. / groups[i].front().height + 1. / groups[j].front().height;
      if (j != first && cost - best <= pixel)
        competition[i] = competition[first] = competition[j] = Competition::NearTie;
    }
  }

  while (!edges.empty())
  {
    const auto [cost, b, a, nb, na] = edges.top();
    edges.pop();
    if (groups[a].size() != na || groups[b].size() != nb)
      continue;
    groups[a].insert(groups[a].end(), groups[b].begin(), groups[b].end());
    competition[a] = std::max(competition[a], competition[b]);
    ids[a] = std::min(ids[a], ids[b]);
    groups[b].clear();
    for (size_t i = 0; i < groups.size(); ++i)
      consider(a, i);
  }
  std::vector<Fix> result;
  for (size_t i = 0; i < groups.size(); ++i)
    if (auto f = Locate(std::move(groups[i])))
    {
      f->id = ids[i];
      f->competition = competition[i];
      result.push_back(std::move(*f));
    }
  return result;
}
} // namespace OASIS::CONES
