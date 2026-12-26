/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "mount.hpp"

#include <algorithm>

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
namespace OASIS::TRAIN
{
void FixedMount::Confirm(int64_t ns, const Lens& lens, const cv::Mat& luma, const cv::Mat& mask)
{
  m_ns = 0;
  if (luma.empty() || luma.type() != CV_8UC1 || !cv::checkRange(lens.optical.matrix) ||
      !cv::checkRange(lens.covariance) || ns <= 0)
    return;
  cv::resize(luma, m_gray, {}, .25, .25, cv::INTER_AREA);
  cv::goodFeaturesToTrack(m_gray, m_points, 96, .015, 15, mask);
  m_ns = ns;
  m_lens = lens;
}
std::optional<Lens> FixedMount::Hold(int64_t ns, const cv::Mat& luma, double& displacement) const
{
  displacement = -1.;
  if (!m_ns || ns <= m_ns || ns - m_ns > 20000000000LL || m_points.size() < 24 ||
      luma.type() != CV_8UC1 || luma.size() != m_gray.size() * 4)
    return {};
  cv::Mat gray;
  cv::resize(luma, gray, m_gray.size(), 0, 0, cv::INTER_AREA);
  std::vector<cv::Point2f> now;
  std::vector<uchar> status;
  std::vector<float> errors;
  cv::calcOpticalFlowPyrLK(m_gray, gray, m_points, now, status, errors, {13, 13}, 2);
  std::vector<double> shifts;
  std::vector<cv::Point2f> kept;
  for (size_t i = 0; i < now.size(); i++)
    if (status[i] && errors[i] < 16)
    {
      shifts.push_back(4 * cv::norm(now[i] - m_points[i]));
      kept.push_back(m_points[i]);
    }
  if (shifts.size() < 24 || shifts.size() * 2 < m_points.size() ||
      cv::boundingRect(kept).area() < m_gray.size().area() / 4)
    return {};
  std::sort(shifts.begin(), shifts.end());
  displacement = shifts[shifts.size() * 3 / 4];
  // Limit Desk to subpixel movement. Also check the tail so that a
  // stationary foreground cannot easily hide a moving background.
  // Half a native pixel is the nearest-neighbour panel sampling radius.
  if (m_lens.fisheye ? !(displacement <= 2.)
                     : !(displacement <= .5 && shifts[shifts.size() * 9 / 10] <= 1.))
    return {};
  Lens held = m_lens;
  const double age = (ns - m_ns) * 1e-9;
  // Common camera errors. Include image motion below the rejection
  // threshold and a mounting allowance increasing with age.
  for (int i = 0; i < 6; i++)
  {
    double scale = i < 3 ? .006 + age * .0005 : .003 + age * .0003;
    held.covariance(i, i) += scale * scale;
  }
  return held;
}
} // namespace OASIS::TRAIN
