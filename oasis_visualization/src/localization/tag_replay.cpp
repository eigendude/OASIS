/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "tilt.hpp"

#include <algorithm>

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
