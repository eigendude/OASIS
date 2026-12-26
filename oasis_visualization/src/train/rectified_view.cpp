/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "rectified_view.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace OASIS::TRAIN
{
RectifiedView::RectifiedView(cv::Size size,
                             const Lens& native,
                             const cv::Matx33d& rotation,
                             const cv::Matx33d& full)
  : m_size(size),
    m_native(native),
    m_rotation(rotation),
    m_projection{full},
    m_identity(native.k == full && cv::norm(native.d) == 0 && rotation == cv::Matx33d::eye())
{
  if (m_identity)
    return;

  // Match Full's fixed-point bilinear sampler. Only pixels with no
  // contributing sensor samples are padding, regardless of scene colour.
  cv::Mat xy, fractions, coverage;
  cv::initUndistortRectifyMap(native.k, native.d, rotation, full, size, CV_16SC2, xy, fractions);
  cv::remap(cv::Mat(size, CV_32F, cv::Scalar(1)), coverage, xy, fractions, cv::INTER_LINEAR,
            cv::BORDER_CONSTANT);
  m_padding = coverage == 0;
}

bool RectifiedView::Matches(cv::Size size,
                            const Lens& native,
                            const cv::Matx33d& rotation,
                            const cv::Matx33d& full) const
{
  return size == m_size && native.k == m_native.k && native.d == m_native.d &&
         rotation == m_rotation && full == m_projection.k;
}

cv::Affine3d RectifiedView::FromWorld(const cv::Affine3d& optical) const
{
  return cv::Affine3d(m_rotation) * optical;
}

void RectifiedView::Rectify(cv::InputOutputArray pixels) const
{
  if (!m_identity && !pixels.empty())
    // Use the same inverse iteration limit and pixel tolerance as Full
    cv::undistortPoints(pixels, pixels, m_native.k, m_native.d, m_rotation, m_projection.k,
                        {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 50, 1e-10});
}

void RectifiedView::DrawPose(cv::Mat& image, const POSE::Person& person) const
{
  if (m_identity)
    return POSE::DrawPose(image, person);

  // MediaPipe coordinates use the first and last pixel centres. Preserve
  // missing landmarks and relative depth, including off-screen joints.
  POSE::Person mapped = person;
  const double x = m_size.width - 1, y = m_size.height - 1;
  for (auto* group : {&mapped.body, &mapped.face, &mapped.leftHand, &mapped.rightHand})
  {
    std::vector<cv::Point2d> points;
    auto visible = [](const cv::Point3f& p)
    { return p.x >= 0 && p.x <= 1 && p.y >= 0 && p.y <= 1; };
    for (const auto& p : *group)
      if (visible(p))
        points.emplace_back(p.x * x, p.y * y);
    Rectify(points);
    auto next = points.begin();
    for (auto& p : *group)
      if (visible(p))
      {
        p.x = next->x / x;
        p.y = next->y / y;
        ++next;
      }
  }
  POSE::DrawPose(image, mapped);
}

void RectifiedView::ClearPadding(cv::Mat& image) const
{
  if (!m_padding.empty())
    image.setTo(cv::Scalar::all(0), m_padding);
}
} // namespace OASIS::TRAIN
