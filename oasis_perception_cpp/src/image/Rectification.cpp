/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "image/Rectification.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace OASIS::IMAGE
{
namespace
{
// Sample every edge pixel. A lens can bow the middle of an edge farther
// out than either corner or move the extremum away from the principal ray.
std::vector<cv::Point2d> Perimeter(cv::Size size)
{
  std::vector<cv::Point2d> pixels;
  pixels.reserve(2 * (size.width + size.height));
  for (int y = 0; y < size.height; ++y)
  {
    pixels.emplace_back(0, y);
    pixels.emplace_back(size.width - 1, y);
  }
  for (int x = 0; x < size.width; ++x)
  {
    pixels.emplace_back(x, 0);
    pixels.emplace_back(x, size.height - 1);
  }
  return pixels;
}

cv::Matx33d Projection(cv::Size size,
                       const cv::Matx33d& K,
                       const cv::Mat& D,
                       const cv::Matx33d& R,
                       bool fisheye,
                       Framing framing)
{
  const auto pixels = Perimeter(size);
  std::vector<cv::Point2d> rays;
  // Bound inverse iteration and converge well below a pixel
  const cv::TermCriteria criteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 50, 1e-10);
  if (fisheye)
    cv::fisheye::undistortPoints(pixels, rays, K, D, cv::noArray(), cv::noArray(), criteria);
  else
    cv::undistortPoints(pixels, rays, K, D, cv::noArray(), cv::noArray(), criteria);

  // Some fisheye fits fold before the corners. OpenCV can return finite
  // sentinel coordinates on failure. Only accept invertible border rays.
  std::vector<cv::Point2d> check;
  if (fisheye)
    cv::fisheye::distortPoints(rays, check, K, D);
  else
  {
    std::vector<cv::Point3d> points;
    points.reserve(rays.size());
    for (const auto& ray : rays)
      points.emplace_back(ray.x, ray.y, 1.0);
    cv::projectPoints(points, cv::Vec3d::all(0), cv::Vec3d::all(0), K, D, check);
  }

  // Work in the original pixel aspect ratio. For Crop take the innermost
  // point on each side. For Full use extrema across all four sides.
  const bool crop = framing == Framing::Crop;
  const double lastX = size.width - 1;
  const double lastY = size.height - 1;
  double left = crop ? -INFINITY : INFINITY;
  double top = left;
  double right = -left;
  double bottom = -top;
  for (size_t i = 0; i < rays.size(); ++i)
  {
    const cv::Vec3d p = K * (R * cv::Vec3d(rays[i].x, rays[i].y, 1.0));
    // Require round-trip error below one linear interpolation table step
    if (!(cv::norm(check[i] - pixels[i]) < 1.0 / static_cast<double>(cv::INTER_TAB_SIZE)) ||
        !(p[2] > 0) || !std::isfinite(p[0] / p[2]) || !std::isfinite(p[1] / p[2]))
      throw std::invalid_argument("Camera calibration cannot invert the complete image boundary");
    const double x = p[0] / p[2];
    const double y = p[1] / p[2];
    if (!crop)
    {
      left = std::min(left, x);
      right = std::max(right, x);
      top = std::min(top, y);
      bottom = std::max(bottom, y);
    }
    else
    {
      if (pixels[i].x == 0)
        left = std::max(left, x);
      if (pixels[i].x == lastX)
        right = std::min(right, x);
      if (pixels[i].y == 0)
        top = std::max(top, y);
      if (pixels[i].y == lastY)
        bottom = std::min(bottom, y);
    }
  }
  if (right <= left || bottom <= top)
    throw std::invalid_argument("No usable rectified rectangle");

  // One uniform scale fits or fills the output without stretching the scene
  const double sx = lastX / (right - left);
  const double sy = lastY / (bottom - top);
  const double scale = crop ? std::max(sx, sy) : std::min(sx, sy);
  const double dx = (lastX - scale * (left + right)) / 2;
  const double dy = (lastY - scale * (top + bottom)) / 2;
  return cv::Matx33d(scale, 0, dx, 0, scale, dy, 0, 0, 1) * K;
}
} // namespace

Rectification::Rectification(cv::Size size,
                             const cv::Matx33d& K,
                             const cv::Mat& D,
                             const cv::Matx33d& R,
                             bool fisheye,
                             Framing framing)
{
  if (size.width < 2 || size.height < 2 || !(K(0, 0) > 0) || !(K(1, 1) > 0))
    throw std::invalid_argument("Missing calibration or invalid image dimensions");
  m_projection = Projection(size, K, D, R, fisheye, framing);
  if (fisheye)
    cv::fisheye::initUndistortRectifyMap(K, D, R, m_projection, size, CV_16SC2, m_xy, m_fractions);
  else
    cv::initUndistortRectifyMap(K, D, R, m_projection, size, CV_16SC2, m_xy, m_fractions);
}

cv::Mat Rectification::Apply(const cv::Mat& image) const
{
  cv::Mat result;
  Apply(image, result);
  return result;
}

void Rectification::Apply(const cv::Mat& image, cv::Mat& result) const
{
  CV_Assert(image.size() == m_xy.size());
  cv::remap(image, result, m_xy, m_fractions, cv::INTER_LINEAR, cv::BORDER_CONSTANT,
            cv::Scalar::all(0));
}
} // namespace OASIS::IMAGE
