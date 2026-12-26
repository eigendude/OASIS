/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "tilt.hpp"

#include <algorithm>
#include <memory>

// Stable array boundary for offline replay without a ROS graph. Inputs are
// N surveyed quads in metres, N OpenCV pixel quads, rectified K, an optional
// joint 6N covariance in SI units and inward plane equations. Return 1 for
// a measured T0 camera, 0 for no solution, 2 for ambiguity and -1 on error.
// The output buffers hold a 4x4 pose, 6x6 posterior and N branch counts.
extern "C" int oasis_tag_pose_v1(int count,
                                 const double* xyz,
                                 const double* uv,
                                 const double* k,
                                 const double* covariance,
                                 double tolerance,
                                 int planeCount,
                                 const double* planes,
                                 double* pose,
                                 double* posterior,
                                 double* modes) noexcept
{
  using namespace OASIS::LOCALIZATION;
  try
  {
    if (count <= 0 || planeCount < 0 || !xyz || !uv || !k || !pose || !posterior || !modes ||
        (planeCount && !planes))
      return -1;
    cv::Mat root, cov;
    if (covariance)
    {
      int n = 6 * count;
      cov = cv::Mat(n, n, CV_64F, const_cast<double*>(covariance));
      cv::Mat v, a;
      if (!cv::checkRange(cov) || cv::norm(cov - cov.t()) > 1e-10 || !cv::eigen(cov, v, a) ||
          v.at<double>(n - 1) < -1e-10 * cv::norm(cov))
        return -1;
      cv::sqrt(cv::max(v, 0.), v);
      root = a.t() * cv::Mat::diag(v) * a;
    }
    std::vector<Print> group(count);
    std::vector<cv::Vec4d> room;
    for (int i = 0; i < planeCount; ++i)
      room.emplace_back(planes + 4 * i);
    for (int i = 0; i < count; ++i)
    {
      auto& p = group[i];
      cv::Vec3d center{};
      for (int j = 4 * i; j < 4 * i + 4; ++j)
      {
        auto x = cv::Vec3d(xyz + 3 * j);
        center += .25 * x;
        p.xyz.emplace_back(x);
        p.uv.emplace_back(uv[2 * j], uv[2 * j + 1]);
      }
      p.landmark.pose.translation(center);
      if (covariance)
      {
        p.landmark.covariance = Cov(cov(cv::Rect(i * 6, i * 6, 6, 6)));
        for (int j = 0; j < root.cols; ++j)
          p.landmark.shared.emplace_back(root.ptr<double>(j) + 6 * i);
      }
    }
    TagReport report;
    auto fix = RegisterTags(group, cv::Matx33d(k), tolerance, report, {}, nullptr,
                            cv::Matx44d::eye() * .5, room);
    for (size_t i = 0; i < report.modes.size(); ++i)
      modes[i] = double(report.modes[i].size());
    if (!fix)
      return report.ambiguous ? 2 : 0;
    std::copy_n(fix->pose.matrix.val, 16, pose);
    std::copy_n(fix->covariance.val, 36, posterior);
    return 1;
  }
  catch (...)
  {
    return -1;
  }
}

namespace
{
using namespace OASIS::LOCALIZATION;

struct Replay
{
  std::vector<Print> map; // Complete, fixed survey in map slot order
  CameraMount mount; // One causal exposure sequence
};
} // namespace

// One handle per camera and calibration revision. Use the complete fixed
// map, even when a frame contains only one observation. The square root
// must have the same column identities across visibility changes.
extern "C" void* oasis_tag_stream_create_v1(int count,
                                            const double* xyz,
                                            const double* centres,
                                            const double* covariance) noexcept
{
  try
  {
    if (count <= 0 || !xyz || !centres || !covariance)
      return nullptr;
    auto stream = std::make_unique<Replay>();
    const int n = 6 * count;
    cv::Mat cov(n, n, CV_64F, const_cast<double*>(covariance)), values, axes;
    if (!cv::checkRange(cov) || cv::norm(cov - cov.t()) > 1e-10 || !cv::eigen(cov, values, axes) ||
        values.at<double>(n - 1) < -1e-10 * cv::norm(cov))
      return nullptr;
    cv::sqrt(cv::max(values, 0.), values);
    cv::Mat root = axes.t() * cv::Mat::diag(values) * axes;
    for (int i = 0; i < count; ++i)
    {
      auto& p = stream->map.emplace_back();
      p.landmark.pose.translation(cv::Vec3d(centres + 3 * i));
      for (int j = 0; j < 4; ++j)
        p.xyz.emplace_back(cv::Vec3d(xyz + 12 * i + 3 * j));
      p.landmark.covariance = Cov(cov(cv::Rect(6 * i, 6 * i, 6, 6)));
      for (int j = 0; j < n; ++j)
        p.landmark.shared.emplace_back(root.ptr<double>(j) + 6 * i);
    }
    return stream.release();
  }
  catch (...)
  {
    return nullptr;
  }
}

extern "C" void oasis_tag_stream_destroy_v1(void* stream) noexcept
{
  delete static_cast<Replay*>(stream);
}

// Slot mask N, detector quads Nx4x2 (rectified px), original ns.
// With commit=0 evaluate a counterfactual from the same pre-exposure state.
// Return 0 unavailable, 1 observed, 2 filtered, 3 confirmed, 4 moving,
// 5 prediction only, -1 invalid input. Diagnostics are peak centroid
// innovation in px, current inlier count and number of planar modes.
// Output pose and covariance use the v1 array convention above.
extern "C" int oasis_tag_stream_step_v1(void* handle,
                                        int64_t stamp,
                                        int movable,
                                        int commit,
                                        const unsigned char* mask,
                                        const double* uv,
                                        const double* k,
                                        double tolerance,
                                        int planeCount,
                                        const double* planes,
                                        const double* tilt,
                                        double* pose,
                                        double* posterior,
                                        double* diagnostics) noexcept
{
  try
  {
    if (!handle || stamp <= 0 || !mask || !uv || !k || !pose || !posterior || !diagnostics ||
        planeCount < 0 || (planeCount && !planes))
      return -1;
    auto& stream = *static_cast<Replay*>(handle);
    std::vector<Print> group;
    for (size_t i = 0; i < stream.map.size(); ++i)
      if (mask[i])
      {
        auto& p = group.emplace_back(stream.map[i]);
        for (int j = 0; j < 4; ++j)
          p.uv.emplace_back(uv[8 * i + 2 * j], uv[8 * i + 2 * j + 1]);
      }
    std::vector<cv::Vec4d> room;
    for (int i = 0; i < planeCount; ++i)
      room.emplace_back(planes + 4 * i);
    std::optional<Tilt> gravity;
    if (tilt && tilt[1] > 0)
      gravity = Tilt{tilt[0], tilt[1]};
    CameraMount trial;
    if (!commit)
      trial = stream.mount;
    auto& mount = commit ? stream.mount : trial;
    auto fix = mount.Observe(group, cv::Matx33d(k), tolerance, gravity, stamp, movable, room);
    diagnostics[0] = mount.InnovationPixels();
    diagnostics[1] = double(mount.Inliers());
    diagnostics[2] = 0;
    for (const auto& modes : mount.Report().modes)
      diagnostics[2] += double(modes.size());
    int status = int(mount.State());
    if (!fix && group.empty())
    {
      fix = mount.Predict(stamp, movable, gravity);
      status = 5;
    }
    else if (fix && gravity)
      FuseTilt(*fix, *gravity, group, cv::Matx33d(k), tolerance);
    if (!fix)
      return 0;
    std::copy_n(fix->pose.matrix.val, 16, pose);
    std::copy_n(fix->covariance.val, 36, posterior);
    return status;
  }
  catch (...)
  {
    return -1;
  }
}
