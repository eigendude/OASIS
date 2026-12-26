/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "association.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace OASIS::CONES
{
namespace
{
using V = cv::Vec3d;
using D = cv::Matx<double, 2, 3>;
using Matrix = cv::Matx33d;
constexpr double SQUARE_HEIGHT = HEIGHT * HEIGHT;
} // namespace

std::optional<cv::Point2d> Project(const Exposure& s, V p)
{
  const V uv = s.k * (s.pose.inv() * p);
  if (!(uv[2] > 0))
    return {};
  return cv::Point2d(uv[0] / uv[2], uv[1] / uv[2]);
}

cv::Matx22d RegistrationNoise(const Exposure& s, V p)
{
  const V d = p - s.pose.translation();
  const auto a = s.k * s.pose.rotation().t();
  const V q = a * d;
  // Homogeneous division times d(optical)/d(T0). Fixed-axis pose
  // increments perturb the relative vector by [-I | cross(d)].
  const D b = D(1, 0, -q[0] / q[2], 0, 1, -q[1] / q[2]) * a * (1. / q[2]);
  const D r = b * Matrix(0, -d[2], d[1], d[2], 0, -d[0], -d[1], d[0], 0);
  cv::Matx<double, 2, 6> j;
  for (int i = 0; i < 2; i++)
    for (int k = 0; k < 3; k++)
    {
      j(i, k) = -b(i, k);
      j(i, k + 3) = r(i, k);
    }
  return j * s.covariance * j.t();
}

std::optional<Correspondence> Correspondence::Load(std::istream& in)
{
  Correspondence head;
  std::string format;
  if (!(in >> format >> head.id) || format != "OASIS-MATCH-1" || !head.id.starts_with("match-") ||
      head.id.size() != 22)
    return {};
  auto next = [&](float& x) { return (in >> x) && std::isfinite(x) && std::abs(x) < 64; };
  for (auto& row : head.weights)
    if (!std::all_of(row.begin(), row.end(), next))
      return {};
  if (!std::all_of(head.bias.begin(), head.bias.end(), next) ||
      !std::all_of(head.output.begin(), head.output.end(), next) || !next(head.intercept) ||
      !(in >> std::ws).eof())
    return {};
  return head;
}

double Correspondence::Score(const Descriptor& x) const
{
  float logit = intercept;
  for (size_t i = 0; i < weights.size(); ++i)
    logit += output[i] *
             std::max(0.f, std::inner_product(x.begin(), x.end(), weights[i].begin(), bias[i]));
  return logit;
}

namespace
{
// Features are pooled symmetrically. Angles enter through the largest
// transverse baseline. No pixel location, camera ID or world origin.
std::optional<Hypothesis> Evaluate(const std::vector<Observation>& group,
                                   const std::vector<size_t>& indices,
                                   const NeuralModel& net,
                                   const Correspondence* head,
                                   std::span<const V> priors)
{
  const auto point = Intersection(group);
  if (!point || !cv::checkRange(*point))
    return {};
  const V p = *point;
  Hypothesis h{p, indices};
  auto& f = h.descriptor;
  double residual = 0, scale = 0, registration = 0, angle = 0, normalized = 0;
  double minimum = 1., base = 0;
  const double n = group.size();
  for (size_t i = 0; i < group.size(); ++i)
  {
    const auto& v = group[i];
    const auto foot = Project(v.source, p), tip = Project(v.source, p + V(0, 0, HEIGHT));
    if (!foot || !tip || v.height < 9 || v.height > 80)
      return {};
    const auto delta = *foot - v.base;
    const auto noise = RegistrationNoise(v.source, p);
    if (!cv::checkRange(noise))
      return {};
    const double sigma = std::sqrt(std::max(0., cv::trace(noise))) / v.height;
    // Uncertain poses widen the half-footprint search by at most
    // another quarter height. Do not treat an unconstrained ray as a match.
    const double error = cv::norm(delta) / v.height;
    const double size = std::abs(cv::norm(*tip - *foot) / v.height - 1.);
    if (error > .45 + std::min(.25, sigma) || size > .45 || sigma > 10.)
      return {};
    // Marginal pose uncertainty is shared across landmarks. Use a
    // conservative N-view envelope, as in Locate. This is a cost only.
    const cv::Vec2d d(delta.x, delta.y);
    const double innovation = d.dot((v.noise + noise * n).inv() * d);
    if (!(innovation >= 0 && innovation <= 25))
      return {};
    normalized += std::sqrt(innovation) / n;
    residual += error / n;
    registration += sigma / n;
    scale += size / n;
    // Saturate evidence beyond the v1 operating point plus eight logit
    // units. A weak ray cannot gain by being paired with a strong one.
    const double evidence = std::clamp((v.score - 4.) / 8., -.5, 1.);
    minimum = std::min(minimum, evidence);
    base += .5 + evidence;
    for (size_t j = 0; j < i; j++)
    {
      const V a = cv::normalize(p - v.source.pose.translation());
      const V b = cv::normalize(p - group[j].source.pose.translation());
      angle = std::max(angle, cv::norm(a.cross(b)));
      // Latent absolute differences in units of ten activation counts
      for (size_t k = 0; k < 8; ++k)
        f[8 + k] += std::abs(v.features[k] - group[j].features[k]) / (5 * n * (n - 1));
    }
  }
  // The Z gate allows the original 18 mm plus uncertain registration,
  // limited to one cone height. A high variance also incurs a cost.
  if (std::abs(p[2]) > std::min(HEIGHT, .018 + HEIGHT * registration))
    return {};
  const auto existence = net.Score(group);
  if (!existence)
    return {};
  h.existence = *existence;
  f[0] = std::abs(p[2]) / HEIGHT;
  f[1] = residual;
  f[2] = normalized;
  f[3] = scale;
  f[4] = angle;
  f[5] = registration;
  f[6] = minimum;
  f[7] = std::clamp(h.existence / 16., -1., 1.);
  if (head && n > 1)
    h.match = head->Score(f);
  // One unit per saved object hypothesis, minus normalized geometric
  // error and a weak learned log-odds adjustment per additional view.
  // Priors can break near ties, never force a missed object into the set.
  double prior = 0;
  for (auto q : priors)
    prior = std::max(prior, .15 * std::exp(-(p - q).dot(p - q) / SQUARE_HEIGHT));
  const double cost =
      f[0] + 2 * residual + .2 * normalized + scale + .15 * std::min(1., registration);
  const double visual = head ? std::clamp((h.existence - 4.) / 16., -.5, .5) : 0.;
  const double correspondence = .35 * std::clamp(h.match, -4., 4.);
  h.utility = h.existence < 4 ? 0 : base + prior + (n - 1) * (1. - cost + visual + correspondence);
  return h;
}
} // namespace

Association Associate(std::span<const Observation> rays,
                      const NeuralModel& net,
                      const Correspondence* head,
                      std::span<const V> priors,
                      std::span<const size_t> anchors)
{
  if (!anchors.empty() && anchors.size() != rays.size())
    throw std::invalid_argument("Mismatched anchors");
  Association result;
  std::vector<WORLD::Offer> offers;
  std::vector<std::vector<size_t>> neighbours(rays.size());
  // Budget in ray solves, retained offers and branch nodes, including
  // counterfactuals. Singletons precede pairs and triples under overload.
  size_t attempts = 0;
  const auto tryGroup = [&](std::vector<size_t> indices)
  {
    if (++attempts > 4096 || offers.size() >= 512)
    {
      result.truncated = true;
      return false;
    }
    std::vector<Observation> group;
    for (auto i : indices)
      group.push_back(rays[i]);
    auto h = Evaluate(group, indices, net, head, priors);
    if (!h)
      return false;
    // A persistent image anchor is also exclusive. Keep contradictory
    // explanations in the diagnostic graph even if they score poorly.
    size_t owner = 0;
    if (!anchors.empty())
      for (auto k : indices)
        if (anchors[k])
        {
          if (owner && owner != anchors[k])
          {
            // Do not lock in a bad cold-start association. A quarter
            // saved-object cost can be overcome by better new evidence.
            h->utility -= .25;
            owner = 0;
            break;
          }
          owner = anchors[k];
        }
    if (owner)
      indices.push_back(rays.size() + owner);
    result.candidates.push_back(*h);
    offers.push_back({std::move(indices), h->utility});
    return true;
  };
  for (size_t i = 0; i < rays.size() && !result.truncated; ++i)
    tryGroup({i});
  for (size_t i = 0; i < rays.size() && !result.truncated; ++i)
    for (size_t j = i + 1; j < rays.size() && !result.truncated; ++j)
      if (rays[i].source.camera != rays[j].source.camera && tryGroup({i, j}))
      {
        neighbours[i].push_back(j);
        neighbours[j].push_back(i);
      }
  // A pair can be parallel if both its members have useful parallax
  // against a third camera. Expand every connected wedge once.
  for (size_t i = 0; i < rays.size() && !result.truncated; ++i)
    for (auto j : neighbours[i])
      for (auto k : neighbours[i])
      {
        if (result.truncated)
          break;
        if (j >= k || rays[j].source.camera == rays[k].source.camera)
          continue;
        if (i > j && std::binary_search(neighbours[j].begin(), neighbours[j].end(), k))
          continue;
        tryGroup({i, j, k});
      }
  result.selected = WORLD::Pack(offers, 12000);
  return result;
}
} // namespace OASIS::CONES
