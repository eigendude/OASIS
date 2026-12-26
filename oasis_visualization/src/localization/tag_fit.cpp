/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "tilt.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

#include <opencv2/calib3d.hpp>

namespace OASIS::LOCALIZATION
{
namespace
{
using Group = std::vector<Print>;
using Fix = std::optional<Estimate>;

cv::Matx33d Cross(cv::Vec3d p)
{
  return {0, -p[2], p[1], p[2], 0, -p[0], -p[1], p[0], 0};
}

Vector Difference(const Estimate& a, const Estimate& b)
{
  auto x = a.pose.translation() - b.pose.translation();
  auto w = cv::Affine3d(a.pose.rotation() * b.pose.rotation().t()).rvec();
  return {x[0], x[1], x[2], w[0], w[1], w[2]};
}

double Distance(const Estimate& a, const Estimate& b)
{
  Cov variance = a.covariance + b.covariance;
  for (size_t i = 0; i < std::min(a.shared.size(), b.shared.size()); ++i)
    variance -= a.shared[i] * b.shared[i].t() + b.shared[i] * a.shared[i].t();
  auto d = Difference(a, b);
  return d.dot(variance.inv(cv::DECOMP_SVD) * d);
}

double Peak(const Print& p, const cv::Matx33d& k, const Estimate& e)
{
  auto view = e.pose.inv();
  double peak = 0;
  for (size_t i = 0; i < 4; ++i)
  {
    auto q = k * (view * cv::Vec3d(p.xyz[i]));
    if (!(q[2] > 0))
      return INFINITY;
    peak = std::max(peak, cv::norm(cv::Point2d(q[0] / q[2], q[1] / q[2]) - p.uv[i]));
  }
  return peak;
}

bool Front(const Print& p, const Estimate& e)
{
  auto normal = (p.xyz[1] - p.xyz[0]).cross(p.xyz[3] - p.xyz[0]);
  return cv::Vec3d(normal).dot(e.pose.translation() - cv::Vec3d(p.xyz[0])) > 0;
}

// Fold independent paper, shared survey and lens uncertainty into the
// pixel covariance before optimization. The linearization is directly
// in T0 metres and fixed-axis radians, even near a Rodrigues branch cut.
Fix Refine(const Group& group,
           const cv::Matx33d& k,
           const cv::Matx44d& lens,
           cv::Affine3d view,
           double limit,
           TagTrial& trial,
           double* cost = nullptr)
{
  auto reject = [&](std::string_view reason) -> Fix
  {
    trial.result = reason;
    return {};
  };
  const int rows = 8 * int(group.size());
  size_t common = 0;
  for (auto& p : group)
    common = std::max(common, p.landmark.shared.size());
  Estimate result{view.inv()};
  // Iteratively reweight corner residuals. The last pass measures information
  // at the accepted state. Never use a previous posterior as new evidence.
  for (int step = 0; step <= 6; ++step)
  {
    const auto eye = result.pose.translation();
    const auto rotation = result.pose.rotation().t();
    cv::Mat j(rows, 6, CV_64F), errors(rows, 1, CV_64F);
    cv::Mat noise = cv::Mat::zeros(rows, rows, CV_64F);
    cv::Mat sources = cv::Mat::zeros(rows, int(common) + 4, CV_64F);
    double peak = 0;
    int row = 0;
    for (const auto& p : group)
    {
      if (!Front(p, result))
        return reject("back_face");
      const auto& modes = p.landmark.shared;
      if (!modes.empty() && modes.size() != common)
        return reject("survey_modes");
      cv::Mat h(8, 6, CV_64F);
      for (int i = 0; i < 4; ++i)
      {
        const cv::Vec3d x(p.xyz[i]);
        const auto q = rotation * (x - eye);
        if (!(q[2] > 0))
          return reject("behind_camera");
        const double u = q[0] / q[2], v = q[1] / q[2], a = k(0, 0) / q[2], b = k(1, 1) / q[2];
        const auto g = cv::Matx<double, 2, 3>(a, 0, -a * u, 0, b, -b * v) * rotation;
        const cv::Vec2d r(k(0, 0) * u + k(0, 2) - p.uv[i].x, k(1, 1) * v + k(1, 2) - p.uv[i].y);
        const int index = row + 2 * i;
        const auto turn = g * Cross(x - eye);
        const auto paper = g * Cross(x - p.landmark.pose.translation());
        const auto optical = cv::Matx<double, 2, 4>(u, 0, 1, 0, 0, v, 0, 1) * lens;
        peak = std::max(peak, cv::norm(r));
        for (int d = 0; d < 2; ++d)
        {
          errors.at<double>(index + d) = r[d];
          // Half-pixel localization floor. Huber transition at three floors.
          noise.at<double>(index + d, index + d) = .25 * std::max(1., cv::norm(r) / 1.5);
          for (int c = 0; c < 3; ++c)
          {
            j.at<double>(index + d, c) = -g(d, c);
            j.at<double>(index + d, 3 + c) = turn(d, c);
            h.at<double>(2 * i + d, c) = g(d, c);
            h.at<double>(2 * i + d, 3 + c) = -paper(d, c);
          }
          for (int c = 0; c < 4; ++c)
            sources.at<double>(index + d, int(common) + c) = optical(d, c);
        }
      }
      Cov independent = p.landmark.covariance;
      if (!modes.empty())
      {
        cv::Mat root = cv::Mat(modes).reshape(1).t();
        independent -= Cov(cv::Mat(root * root.t()));
        cv::Vec<double, 6> eigen;
        if (!cv::eigen(independent, eigen) || eigen[5] < -1e-10 * cv::norm(p.landmark.covariance))
          return reject("survey_covariance");
        cv::Mat block = sources(cv::Rect(0, row, int(common), 8));
        cv::gemm(h, root, 1, cv::noArray(), 0, block);
      }
      cv::Mat diagonal = noise(cv::Rect(row, row, 8, 8));
      diagonal += h * cv::Mat(independent) * h.t();
      row += 8;
    }
    trial.peak = peak;
    // Save norms already evaluated in the final linearization. A failed
    // solve has no posterior from which to reconstruct the residuals.
    trial.errors.resize(group.size());
    for (int i = 0; i < rows; i += 2)
      trial.errors[i / 8][(i % 8) / 2] = cv::norm(cv::Vec2d(errors.ptr<double>(i)));
    noise += sources * sources.t();
    cv::Mat weighted;
    if (!cv::solve(noise, j, weighted, cv::DECOMP_CHOLESKY))
      return reject("noise_covariance");
    cv::Mat information = weighted.t() * j, posterior;
    // Eight digits of dynamic range in the scaled residual derivative.
    trial.reciprocal = cv::invert(information, posterior, cv::DECOMP_SVD);
    if (!(trial.reciprocal > 1.e-14))
      return reject("ill_conditioned");
    cv::Mat gain = posterior * weighted.t();
    cv::Mat update = -gain * errors;
    if (!cv::checkRange(update))
      return reject("nonfinite_step");
    if (step == 6 || cv::norm(update) < 1.e-9)
    {
      if (!(peak <= limit))
        return reject("pixel_gate");
      if (!cv::checkRange(posterior))
        return reject("posterior");
      result.covariance = Cov(cv::Mat((posterior + posterior.t()) * .5));
      {
        cv::Mat factors = -gain * sources;
        for (int i = 0; i < factors.cols; ++i)
          result.shared.emplace_back(Vector(factors.col(i)));
      }
      if (cost)
      {
        cv::Mat whitened;
        if (!cv::solve(noise, errors, whitened, cv::DECOMP_CHOLESKY))
          return reject("whitening");
        *cost = errors.dot(whitened);
      }
      trial.result = "fit";
      return result;
    }
    // Optical residuals in the map were calibrated on a fixed grid.
    // Limit the displacement of a feasible LM solution to one detector
    // noise floor in total image norm. This keeps weak common modes
    // from undoing the measured ray alignment.
    if (group.size() > 1 && peak <= limit)
    {
      double length = cv::norm(j * update);
      if (length > .5)
        update *= .5 / length;
      step = 5;
    }
    cv::Vec3d delta(update.ptr<double>()), angle(update.ptr<double>(3));
    // Retain all hard pixel bounds during the weighted step. A weak
    // direction in the map must not move a feasible joint seed outside
    // the image gate. Recompute information at the constrained solution.
    for (double scale = 1.; scale > 1.e-5; scale *= .5)
    {
      auto candidate = result;
      candidate.pose = cv::Affine3d(cv::Affine3d(angle * scale).rotation() * result.pose.rotation(),
                                    eye + delta * scale);
      if (std::all_of(group.begin(), group.end(), [&](const auto& p)
                      { return Peak(p, k, candidate) <= std::max(peak, limit); }))
      {
        result = candidate;
        break;
      }
      if (scale < 2.e-5)
        step = 5;
    }
  }
  return reject("iteration_limit");
}

Fix Joint(const Group& prints,
          const cv::Matx33d& k,
          const cv::Matx44d& lens,
          double tolerance,
          TagTrial& trial)
{
  std::vector<cv::Point3d> x;
  std::vector<cv::Point2d> y;
  for (const auto& p : prints)
  {
    x.insert(x.end(), p.xyz.begin(), p.xyz.end());
    y.insert(y.end(), p.uv.begin(), p.uv.end());
  }
  cv::Vec3d r, t;
  if (!cv::solvePnP(x, y, k, cv::noArray(), r, t, false, cv::SOLVEPNP_SQPNP))
  {
    trial.result = "sqpnp";
    return {};
  }
  cv::solvePnPRefineLM(x, y, k, cv::noArray(), r, t);
  return Refine(prints, k, lens, {r, t}, tolerance, trial);
}
} // namespace

std::optional<Estimate> RegisterTags(const Group& prints,
                                     const cv::Matx33d& k,
                                     double tolerance,
                                     TagReport& report,
                                     std::optional<Tilt> gravity,
                                     const Estimate* previous,
                                     const cv::Matx44d& lens,
                                     const std::vector<cv::Vec4d>& boundaries)
{
  report = {};
  auto reject = [&](std::string_view reason) -> Fix
  {
    report.result = reason;
    return {};
  };
  if (prints.empty())
    return reject("no_geometry");
  if (!cv::checkRange(k) || !(k(0, 0) > 0 && k(1, 1) > 0 && tolerance > 0))
    return reject("calibration");
  auto inside = [&](const Estimate& e)
  {
    auto c = e.pose.translation();
    for (auto& wall : boundaries)
      if (wall.dot(cv::Vec4d(c[0], c[1], c[2], 1)) < 0)
        return false;
    return true;
  };
  auto finish = [&](Fix fit) -> Fix
  {
    if (!fit)
      return reject("consensus_fit");
    if (!inside(*fit))
      return reject("boundary");
    for (auto& p : prints)
    {
      report.peak.push_back(Peak(p, k, *fit));
      auto& errors = report.corners.emplace_back();
      for (int i = 0; i < 4; ++i)
      {
        auto q = k * (fit->pose.inv() * cv::Vec3d(p.xyz[i]));
        errors[i] = q[2] > 0 ? cv::norm(cv::Point2d(q[0] / q[2], q[1] / q[2]) - p.uv[i]) : INFINITY;
      }
    }
    report.result = "accepted";
    return fit;
  };
  std::vector<double> costs;
  for (const auto& p : prints)
  {
    report.invalid = int(&p - prints.data());
    if (p.xyz.size() != 4 || p.uv.size() != 4 || !cv::checkRange(p.xyz) || !cv::checkRange(p.uv))
      return reject("corners");
    for (int i = 0; i < 4; ++i)
      if (!((p.uv[(i + 1) % 4] - p.uv[i]).cross(p.uv[(i + 2) % 4] - p.uv[(i + 1) % 4]) < 0))
        return reject("winding");
    report.invalid = -1;
    // Defer individual IPPE solves on redundant exposures. Joint
    // information and leave-one-out errors usually settle them.
    if (prints.size() > 2)
      continue;
    auto& branches = report.modes.emplace_back();
    // Project the survey onto its local plane for IPPE initialization only.
    // All scoring and refinement use the measured, unflattened corner array.
    auto a = cv::normalize(cv::Vec3d(p.xyz[1] - p.xyz[0]));
    auto z = cv::normalize(a.cross(cv::Vec3d(p.xyz[3] - p.xyz[0])));
    if (cv::norm(z) < .99)
    {
      report.invalid = int(&p - prints.data());
      return reject("degenerate_plane");
    }
    auto b = z.cross(a);
    cv::Affine3d plane(cv::Matx33d(a[0], b[0], z[0], a[1], b[1], z[1], a[2], b[2], z[2]),
                       cv::Vec3d(p.xyz[0]));
    std::vector<cv::Point3d> local;
    for (auto& x : p.xyz)
    {
      auto q = plane.inv() * cv::Vec3d(x);
      local.emplace_back(q[0], q[1], 0.);
    }
    std::vector<cv::Vec3d> r, t;
    cv::solvePnPGeneric(local, p.uv, k, cv::noArray(), r, t, false, cv::SOLVEPNP_IPPE);
    for (size_t i = 0; i < r.size(); ++i)
    {
      auto& trial = report.trials.emplace_back("ippe", int(&p - prints.data()), int(i));
      if (!cv::checkRange(r[i]) || !cv::checkRange(t[i]))
      {
        trial.result = "nonfinite_seed";
        continue;
      }
      double cost = 0;
      auto e =
          Refine({p}, k, lens, cv::Affine3d(r[i], t[i]) * plane.inv(), tolerance, trial, &cost);
      if (!e)
        continue;
      if (!inside(*e))
      {
        trial.result = "boundary";
        continue;
      }
      if (gravity && gravity->variance > 0)
        if (auto angle = CameraTilt(*e))
          cost += std::pow(angle->radians - gravity->radians, 2) /
                  (angle->variance + gravity->variance);
      if (previous && Peak(p, k, *previous) <= tolerance)
        cost += Distance(*e, *previous);
      branches.push_back(*e);
      trial.score = cost;
      costs.push_back(cost);
    }
  }
  if (prints.size() == 1)
  {
    auto& m = report.modes.front();
    if (m.empty())
      return reject("no_planar_mode");
    if (m.size() == 2 && costs[1] < costs[0])
    {
      std::swap(costs[0], costs[1]);
      std::swap(m[0], m[1]);
    }
    auto best = m[0];
    if (previous && Peak(prints[0], k, *previous) <= tolerance && inside(*previous))
    {
      auto held = *previous;
      auto diff = Difference(best, held);
      held.covariance += diff * diff.t();
      return finish(held);
    }
    if (m.size() == 2)
    {
      auto diff = Difference(m[1], best);
      // Do not collapse separated branches without three-sigma odds.
      if (costs[1] - costs[0] < 9 && Distance(m[0], m[1]) > 9)
      {
        report.ambiguous = true;
        return reject("planar_ambiguity");
      }
      best.covariance += diff * diff.t() * (1 / (1 + std::exp(.5 * (costs[1] - costs[0]))));
    }
    // A second-order angular projection term larger than the pixel gate
    // invalidates the first-order covariance used here.
    if (.5 * std::max(k(0, 0), k(1, 1)) * cv::trace(best.covariance.get_minor<3, 3>(3, 3)) >
        tolerance)
      return reject("angular_uncertainty");
    // Reject a cold start if even the 95% camera-centre region
    // cannot resolve the diagonal of its own reference. Use the trace
    // bound on the largest eigenvalue, independent of T0 orientation.
    if (2.796 * std::sqrt(cv::trace(best.covariance.get_minor<3, 3>(0, 0))) >
        cv::norm(prints[0].xyz[0] - prints[0].xyz[2]))
      return reject("position_uncertainty");
    if (gravity && gravity->variance > 0)
    {
      auto v = CameraTilt(best);
      if (!v || std::abs(v->radians - gravity->radians) > 5 * CV_PI / 180)
        return reject("gravity");
    }
    return finish(best);
  }
  if (prints.size() == 2)
  {
    double separation = INFINITY;
    for (auto& a : report.modes[0])
      for (auto& b : report.modes[1])
        separation = std::min(separation, Distance(a, b));
    report.separation = separation;
    // Jointly evaluate both even on disagreement. Six-dimensional 99.9%
    // innovation gate. A pair cannot determine which mount has moved.
    auto both = Joint(prints, k, lens, tolerance, report.trials.emplace_back("joint"));
    if (!both || (std::isfinite(separation) && separation > 22.458))
    {
      report.ambiguous = true;
      return reject(both ? "pair_disagreement" : "pair_fit");
    }
    return finish(both);
  }
  auto all = Joint(prints, k, lens, tolerance, report.trials.emplace_back("joint"));
  std::vector<Estimate> subsets, strong;
  for (size_t i = 0; i < prints.size(); ++i)
  {
    auto subset = prints;
    subset.erase(subset.begin() + i);
    auto fit = Joint(subset, k, lens, tolerance, report.trials.emplace_back("omit", int(i)));
    report.omitted.push_back(fit ? Peak(prints[i], k, *fit) : NAN);
    if (fit && report.omitted.back() > tolerance)
    {
      subsets.push_back(*fit);
      if (report.omitted.back() > 2 * tolerance &&
          std::all_of(subset.begin(), subset.end(),
                      [&](auto& p) { return Peak(p, k, *fit) <= .5; }))
        strong.push_back(*fit);
    }
  }
  // A high-leverage displaced sheet can pull every residual under
  // the gate. Check whether its removal explains that error on the
  // remaining prints with no other credible exclusion.
  // Poorly spread remaining prints may predict a good high-leverage
  // observation badly. An omission alone cannot invalidate a joint
  // solution whose every corner is inside the robust loss transition.
  if (strong.size() == 1 && (!all || std::any_of(prints.begin(), prints.end(), [&](const Print& p)
                                                 { return Peak(p, k, *all) > 1.5; })))
    return finish(strong.front());
  if (all)
    return finish(all);
  if (subsets.size() == 1)
    return finish(subsets.front());
  // After multiple displaced sheets, score candidate pairs on every
  // original corner. Accept only a unique maximum whole-print consensus.
  if (subsets.empty() && prints.size() >= 4)
  {
    std::vector<size_t> best;
    bool tied = false;
    for (size_t i = 1; i < prints.size(); ++i)
      for (size_t j = 0; j < i; ++j)
      {
        auto pair = Joint({prints[j], prints[i]}, k, lens, tolerance,
                          report.trials.emplace_back("pair", int(j), int(i)));
        if (!pair)
          continue;
        std::vector<size_t> in;
        for (size_t n = 0; n < prints.size(); ++n)
          if (Peak(prints[n], k, *pair) <= tolerance)
            in.push_back(n);
        if (in.size() > best.size())
        {
          best = in;
          tied = false;
        }
        else if (in.size() == best.size() && in != best)
          tied = true;
      }
    if (!tied && best.size() * 2 >= prints.size())
    {
      Group group;
      for (auto i : best)
        group.push_back(prints[i]);
      // A split needs two independently plausible branches. Reject
      // pairs whose geometry is incompatible with either observation.
      if (group.size() == 2)
      {
        // Do not bridge an even split if an excluded quad cannot
        // itself be explained by a displaced intact sheet.
        for (auto& p : prints)
        {
          TagReport one;
          RegisterTags({p}, k, tolerance, one, gravity, nullptr, lens, boundaries);
          if (one.modes.empty())
            return reject("split_invalid");
          report.modes.push_back(std::move(one.modes.front()));
        }
        if (std::any_of(report.modes.begin(), report.modes.end(),
                        [](auto& modes) { return modes.empty(); }))
          return reject("split_modes");
        TagReport pair;
        auto fit = RegisterTags(group, k, tolerance, pair, gravity, nullptr, lens, boundaries);
        if (!fit || !std::isfinite(pair.separation))
          return reject("split_pair");
        return finish(fit);
      }
      return finish(Joint(group, k, lens, tolerance, report.trials.emplace_back("consensus")));
    }
    report.ambiguous = tied;
    return reject(tied ? "consensus_tie" : "insufficient_consensus");
  }
  report.ambiguous = subsets.size() > 1;
  return reject(report.ambiguous ? "multiple_exclusions" : "no_consensus");
}

std::optional<Estimate> Tags(const Group& prints, const cv::Matx33d& k, double tolerance)
{
  TagReport report;
  return RegisterTags(prints, k, tolerance, report);
}

std::optional<Estimate> DeskTags(const Group& prints, const cv::Matx33d& k, double tolerance)
{
  return Tags(prints, k, tolerance);
}

std::optional<Estimate> CameraMount::Predict(int64_t stamp,
                                             bool movable,
                                             std::optional<Tilt> gravity) const
{
  if (!m_reference || stamp <= m_stamp)
    return {};
  const double dt = (stamp - m_stamp) * 1e-9;
  // Reachability allowances for a displaced mount, not measured speeds.
  // Expire movable predictions after two frames and fixed ones at 250 ms.
  if (dt > (movable ? .135 : .25))
    return {};
  auto prediction = *m_reference;
  double travel = dt * (movable ? .5 : .1), angle = dt * (movable ? 1. : .2);
  for (int i = 0; i < 3; ++i)
  {
    prediction.covariance(i, i) += travel * travel;
    prediction.covariance(i + 3, i + 3) += angle * angle;
  }
  if (gravity)
    if (auto a = CameraTilt(prediction))
      if (std::pow(gravity->radians - a->radians, 2) > 9 * (gravity->variance + a->variance))
        return {};
  return prediction;
}

std::optional<Estimate> CameraMount::Observe(const Group& prints,
                                             const cv::Matx33d& k,
                                             double tolerance,
                                             std::optional<Tilt> gravity,
                                             int64_t stamp,
                                             bool movable,
                                             const std::vector<cv::Vec4d>& boundaries)
{
  if (k != m_k)
  {
    m_reference.reset();
    m_k = k;
  }
  auto prior = stamp ? Predict(stamp, movable, gravity) : m_reference;
  auto fix = RegisterTags(prints, k, tolerance, m_report, gravity, prior ? &*prior : nullptr,
                          cv::Matx44d::eye() * .5, boundaries);
  if (fix && (prints.size() > 1 || !prior || Peak(prints.front(), k, *prior) > tolerance))
  {
    m_reference = fix;
    m_stamp = stamp;
  }
  return fix;
}
} // namespace OASIS::LOCALIZATION
