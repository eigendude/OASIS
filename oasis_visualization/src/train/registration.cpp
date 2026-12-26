/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "registration.hpp"

#include "tv.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/calib3d.hpp>

namespace OASIS::TRAIN
{
namespace
{
// Maximum inlier error at 1080p, allowing for lens and survey residuals
constexpr double INLIER_PX = 3.0;

bool InFrame(const Quad& quad)
{
  return std::all_of(quad.begin(), quad.end(), [](const auto& p)
                     { return p.x >= 0 && p.x < 1920 && p.y >= 0 && p.y < 1080; });
}

double Error(const cv::Affine3d& pose,
             const cv::Matx33d& k,
             const cv::Point3d& world,
             const cv::Point2d& uv)
{
  const cv::Vec3d p = k * (pose * cv::Vec3d(world));
  if (!(p[2] > .05))
    return INFINITY;
  return cv::norm(cv::Point2d(p[0] / p[2], p[1] / p[2]) - uv);
}
} // namespace

bool ValidCovariance(const cv::Matx<double, 6, 6>& covariance)
{
  if (!cv::checkRange(covariance))
    return false;
  for (int i = 0; i < 6; ++i)
    if (covariance(i, i) <= 0)
      return false;
  // Relative tolerance for roundoff in a symmetric PSD matrix
  const double tolerance = cv::norm(covariance) * 1e-10;
  cv::Vec<double, 6> values;
  return cv::norm(covariance - covariance.t()) <= tolerance && cv::eigen(covariance, values) &&
         values[5] >= -tolerance;
}

FalconCheck CheckFalcon(const Scene& scene, const Corners& observations, const cv::Affine3d& pose)
{
  bool baseline = false;
  std::optional<size_t> outlier;
  size_t agreeing = 0;
  double worst = 0.;
  for (size_t id = 0; id < observations.size(); ++id)
  {
    if (!scene.prints.at(id).reference || !observations[id])
      continue;
    const auto& quad = *observations[id];
    if (!InFrame(quad))
      return {ProjectionSupport::Conflict};
    double peak = 0.;
    for (size_t j = 0; j < quad.size(); ++j)
    {
      const cv::Point3d world(cv::Vec3d(scene.opticalTags.ptr<double>(4 * id + j)));
      const double error = Error(pose, scene.falconK, world, quad[j]);
      if (!std::isfinite(error))
        return {ProjectionSupport::Conflict};
      peak = std::max(peak, error);
    }
    // The full-grid survey allows 5 px per corner on a whole print
    if (peak > 5.)
    {
      if (outlier)
        return {ProjectionSupport::Conflict};
      outlier = id;
      continue;
    }
    ++agreeing;
    worst = std::max(worst, peak);
    // Require the same one-eighth-frame baseline as the T0 camera fit
    for (size_t j = 0; j < id; ++j)
      if (scene.prints[j].reference && j != outlier && observations[j])
        baseline |= cv::norm(quad.front() - observations[j]->front()) >= 240.;
  }
  // As in the observer's retry, only three or more complete prints
  // inside the 4 px corner fit can outweigh a single inconsistent print.
  if (outlier && (!baseline || agreeing < 3 || worst >= 4.))
    return {ProjectionSupport::Conflict};
  return {baseline ? ProjectionSupport::Verified : ProjectionSupport::Partial, outlier};
}

bool ConfirmsHallway(const Scene& scene, const Corners& observations, const cv::Affine3d& pose)
{
  int support = 0;
  int conflicts = 0;
  for (size_t id = 0; id < observations.size(); ++id)
  {
    if (!scene.prints.at(id).reference || !observations[id] || !InFrame(*observations[id]))
      continue;
    bool agrees = true;
    for (size_t j = 0; j < 4; ++j)
    {
      const cv::Point3d world(cv::Vec3d(scene.hallwayTags.ptr<double>(4 * id + j)));
      agrees &= Error(pose, scene.hallwayK, world, (*observations[id])[j]) <= INLIER_PX;
    }
    if (agrees)
      ++support;
    else
      ++conflicts;
  }
  // Never retain the pose on an empty frame or an even split
  return support > conflicts;
}

std::optional<cv::Affine3d> RegisterHallway(const Scene& scene,
                                            const Corners& observations,
                                            const std::optional<cv::Affine3d>& previous)
{
  const auto& k = scene.hallwayK;
  std::vector<cv::Point3d> xyz;
  std::vector<cv::Point2d> uv;
  for (size_t id = 0; id < observations.size(); ++id)
  {
    if (!scene.prints.at(id).reference || !observations[id])
      continue;
    const auto& quad = *observations[id];
    if (!InFrame(quad))
      continue;
    for (size_t j = 0; j < 4; ++j)
    {
      xyz.emplace_back(cv::Vec3d(scene.hallwayTags.ptr<double>(4 * id + j)));
      uv.push_back(quad[j]);
    }
  }
  // At least two independent prints. One small planar quad is ambiguous.
  if (xyz.size() < 8)
    return {};
  cv::Vec3d r, t;
  if (!cv::solvePnPRansac(xyz, uv, k, cv::noArray(), r, t, false, 100, INLIER_PX))
    return {};
  const cv::Affine3d provisional(r, t);
  std::vector<cv::Point3d> accepted;
  std::vector<cv::Point2d> pixels;
  double span = 0.;
  for (size_t i = 0; i < xyz.size(); i += 4)
  {
    bool good = true;
    for (size_t j = i; j < i + 4; ++j)
      good &= Error(provisional, k, xyz[j], uv[j]) <= INLIER_PX;
    if (good)
    {
      // Reject entire inconsistent prints before refining the pose
      accepted.insert(accepted.end(), xyz.begin() + i, xyz.begin() + i + 4);
      pixels.insert(pixels.end(), uv.begin() + i, uv.begin() + i + 4);
      for (size_t j = 0; j < pixels.size(); j += 4)
        span = std::max(span, cv::norm(pixels[j] - uv[i]));
    }
  }
  // Require a useful baseline (about 1/8 frame) for a two-tag solve.
  // With additional prints, require agreement from at least three.
  if (accepted.size() < std::min<size_t>(12, xyz.size()) || span < 240.)
    return {};
  cv::solvePnPRefineLM(accepted, pixels, k, cv::noArray(), r, t);
  const cv::Affine3d result(r, t);
  double maxPrevious = 0.;
  for (size_t i = 0; i < accepted.size(); ++i)
  {
    if (!(Error(result, k, accepted[i], pixels[i]) <= INLIER_PX))
      return {};
    if (previous)
      maxPrevious = std::max(maxPrevious, Error(*previous, k, accepted[i], pixels[i]));
  }
  // Avoid rebuilding a 1,239-pose grid for detector noise. Always test
  // against the retained pose so a slow pan accumulates past the threshold.
  if (previous && maxPrevious < .75)
    return previous;
  return result;
}
} // namespace OASIS::TRAIN
