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
  std::vector<LOCALIZATION::Print> confirmed;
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
    auto& p = confirmed.emplace_back();
    for (size_t i = 0; i < 4; ++i)
    {
      p.xyz.emplace_back(cv::Vec3d(scene.opticalTags.ptr<double>(4 * id + i)));
      p.uv.push_back(quad[i]);
    }
  }
  // This tests an existing projection on delayed pixels. It cannot
  // initialize a pose. Require redundancy outside any one common sheet
  // before extending a lease past an independently measured exposure.
  bool resolved = false;
  if (!confirmed.empty())
  {
    std::vector<cv::Point3d> xyz;
    for (auto& print : confirmed)
      xyz.insert(xyz.end(), print.xyz.begin(), print.xyz.end());
    cv::Mat jac;
    std::vector<cv::Point2d> uv;
    cv::projectPoints(xyz, pose.rvec(), pose.translation(), scene.falconK, cv::noArray(), uv, jac);
    cv::Mat inv;
    resolved = confirmed.size() > 1 && cv::invert(jac.colRange(0, 6), inv, cv::DECOMP_SVD) > 1e-7;
  }
  // With a displaced sheet, require independent redundancy before
  // renewing a display lease from delayed detections.
  if (outlier && (!resolved || agreeing < 3 || worst >= 4.))
    return {ProjectionSupport::Conflict};
  return {resolved ? ProjectionSupport::Verified : ProjectionSupport::Partial, outlier};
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
                                            const std::optional<cv::Affine3d>& previous,
                                            LOCALIZATION::Estimate* posterior,
                                            LOCALIZATION::CameraMount* mount,
                                            int64_t stamp,
                                            HallwayFit* trace)
{
  if (trace)
  {
    *trace = {};
    trace->gate = INLIER_PX;
  }
  std::vector<LOCALIZATION::Print> prints;
  if (observations.size() != scene.prints.size())
    return {};
  if (trace)
    trace->stage = "survey_covariance";
  cv::Mat values, axes;
  if (!cv::eigen(scene.tagPoseCov, values, axes))
    return {};
  cv::sqrt(cv::max(values, 0.), values);
  cv::Mat factors = axes.t() * cv::Mat::diag(values) * axes;
  for (size_t i = 0; i < observations.size(); ++i)
  {
    if (!scene.prints[i].reference || !observations[i] || !InFrame(*observations[i]))
      continue;
    if (trace)
      trace->slots.push_back(i);
    auto& p = prints.emplace_back();
    cv::Vec3d center{};
    for (int j = 0; j < 4; ++j)
    {
      cv::Vec3d point(scene.hallwayTags.ptr<double>(4 * i + j));
      p.xyz.emplace_back(point);
      p.uv.push_back((*observations[i])[j]);
      center += .25 * cv::Vec3d(scene.tags.ptr<double>(4 * i + j));
    }
    p.landmark.pose.translation(center);
    p.landmark.covariance = LOCALIZATION::Cov(scene.tagPoseCov(cv::Rect(6 * i, 6 * i, 6, 6)));
    for (int j = 0; j < factors.cols; ++j)
      p.landmark.shared.emplace_back(factors.ptr<double>(j) + 6 * i);
  }
  if (trace)
  {
    trace->stage = "solver";
    if (mount)
      if (const auto prior = mount->Predict(stamp, false, {}))
      {
        const auto view = prior->pose.inv();
        for (const auto& p : prints)
        {
          auto& norms = trace->prior.emplace_back();
          for (size_t j = 0; j < norms.size(); ++j)
            norms[j] = Error(view, scene.hallwayK, p.xyz[j], p.uv[j]);
        }
      }
  }
  LOCALIZATION::TagReport scratch;
  auto& report = trace ? trace->independent : scratch;
  std::vector<cv::Vec4d> boundaries{{0, 1, 0, 0}};
  if (cv::norm(scene.w1Plane) > 0)
    boundaries.push_back(scene.w1Plane);
  auto result =
      mount ? mount->Observe(prints, scene.hallwayK, INLIER_PX, {}, stamp, false, boundaries)
            : LOCALIZATION::RegisterTags(prints, scene.hallwayK, INLIER_PX, report, {}, nullptr,
                                         cv::Matx44d::eye() * .5, boundaries);
  if (!result)
    return {};
  if (posterior)
    *posterior = *result;
  // Subpixel jitter does not justify rebuilding the optical sampling grid.
  if (previous && !mount)
  {
    double peak = 0.;
    for (auto& p : prints)
      for (size_t i = 0; i < 4; ++i)
        peak = std::max(peak, Error(*previous, scene.hallwayK, p.xyz[i], p.uv[i]));
    if (peak < .75)
    {
      if (posterior)
      {
        auto delta = previous->inv().translation() - result->pose.translation();
        auto angle = cv::Affine3d(previous->rotation().t() * result->pose.rotation().t()).rvec();
        LOCALIZATION::Vector d(delta[0], delta[1], delta[2], angle[0], angle[1], angle[2]);
        posterior->pose = previous->inv();
        posterior->covariance += d * d.t();
      }
      return previous;
    }
  }
  return result->pose.inv();
}
} // namespace OASIS::TRAIN
