/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "vision.hpp"
namespace OASIS::TRAIN
{
// Check the original key image on every reuse. No chaining of flow,
// extrapolation of the camera or renewal of the registration lifetime.
class FixedMount
{
public:
  void Confirm(int64_t ns, const Lens& lens, const cv::Mat& luma, const cv::Mat& mask = {});
  std::optional<Lens> Hold(int64_t ns, const cv::Mat& luma, double& displacement) const;

private:
  int64_t m_ns{};
  Lens m_lens;
  cv::Mat m_gray;
  std::vector<cv::Point2f> m_points;
};
} // namespace OASIS::TRAIN
