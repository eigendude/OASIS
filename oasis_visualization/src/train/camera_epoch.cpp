/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera_epoch.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>
namespace OASIS::TRAIN
{
namespace
{
// Falcon keeps its existing placement lifetime. Desk can move at any
// exposure. Permit only two nominal 15 Hz intervals with clock rounding.
int64_t Lifetime(const Lens& lens)
{
  return lens.fisheye ? 20000000000LL : 135000000;
}
bool Matches(const Lens& a, const Lens& b)
{
  return a.fisheye == b.fisheye && a.k == b.k && a.d == b.d;
}
bool Nearby(const Lens& a, const Lens& b, double d, double r)
{
  return cv::norm(a.optical.inv().translation() - b.optical.inv().translation()) <= d &&
         cv::norm((a.optical * b.optical.inv()).rvec()) <= r;
}
} // namespace
void CameraEpoch::Clear()
{
  m_count = 0;
  m_guard = {};
  m_mask.release();
}
bool CameraEpoch::Observe(int64_t ns, const Lens& lens, const cv::Mat& y, bool persistent)
{
  if (ns <= m_stamp)
    return false;
  if (m_stamp && ns - m_stamp > Lifetime(lens))
    Clear();
  m_stamp = ns;
  if (y.type() != CV_8UC1 || y.size() != cv::Size(1920, 1080) || !cv::checkRange(lens.k) ||
      !cv::checkRange(lens.d) || !cv::checkRange(lens.optical.matrix) ||
      !cv::checkRange(lens.covariance) || lens.k(0, 0) <= 0 || lens.k(1, 1) <= 0 ||
      std::abs(cv::determinant(lens.optical.rotation()) - 1.) > .001)
  {
    Clear();
    return false;
  }
  for (int i = 0; i < 6; i++)
    if (lens.covariance(i, i) <= 0)
    {
      Clear();
      return false;
    }
  if (!m_count || !Matches(lens, m_origin) || !Nearby(lens, m_origin, .012, .009) ||
      !Nearby(lens, m_estimate, .008, .006))
  {
    Clear();
    m_count = 1;
    m_estimate = m_origin = lens;
    m_size = y.size();
    return false;
  }
  // Desk registration already owns temporal localization. Use its last
  // measurement unchanged, including pose cross terms. Legacy Falcon keeps
  // the existing bounded average within one verified stationary placement.
  // Bounded influence in the local rotation tangent. Retain shared
  // registration error even after thousands of coincident observations.
  m_count = std::min(12, m_count + 1);
  const double weight = 1. / m_count;
  if (persistent || !lens.fisheye)
    m_estimate = lens;
  else
  {
    auto a = m_estimate.optical.inv(), b = lens.optical.inv();
    auto delta = (b * a.inv()).rvec();
    auto center = a.translation() * (1. - weight) + b.translation() * weight;
    m_estimate.optical =
        cv::Affine3d(cv::Affine3d(delta * weight).rotation() * a.rotation(), center).inv();
    m_estimate.covariance = m_estimate.covariance * (1. - weight) + lens.covariance * weight;
  }
  if (m_count < 3)
    return false;
  // Static checks exclude the swept vehicle envelope including its
  // wheels, roof and a registration margin. No image of the vehicle
  // can become a feature anchor for the next registration.
  if (m_mask.empty())
  {
    m_mask = cv::Mat(y.size() / 4, CV_8U, cv::Scalar(255));
    for (double s = 0; s < m_scene.Length(); s += .05)
    {
      const auto pose = m_scene.Pose(s);
      std::vector<cv::Point> pixels;
      for (double x : {-.05, .21})
        for (double b : {-.07, .07})
          for (double z : {-.035, .19})
          {
            auto q = pose * cv::Vec3d(x, b, z);
            if ((m_estimate.optical * q)[2] > .05)
              pixels.push_back(m_estimate.Pixel(q) * .25);
          }
      if (pixels.size() >= 3)
      {
        std::vector<cv::Point> hull;
        cv::convexHull(pixels, hull);
        cv::fillConvexPoly(m_mask, hull, cv::Scalar(0));
      }
    }
    cv::erode(m_mask, m_mask, cv::Mat(), {-1, -1}, 8);
  }
  m_guard.Confirm(ns, m_estimate, y, m_mask);
  return true;
}
std::optional<Lens> CameraEpoch::Project(int64_t ns,
                                         const Lens& intrinsics,
                                         const cv::Mat& y,
                                         double& shift)
{
  shift = -1;
  if (!m_count || ns <= m_stamp)
    return {};
  if (y.size() != m_size || !Matches(intrinsics, m_origin) || ns - m_stamp > Lifetime(intrinsics))
  {
    Clear();
    return {};
  }
  if (m_count < 3)
    return {};
  auto result = m_guard.Hold(ns, y, shift);
  if (!result)
    Clear();
  return result;
}
} // namespace OASIS::TRAIN
