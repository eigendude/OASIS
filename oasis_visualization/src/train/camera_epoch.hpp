/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "mount.hpp"
namespace OASIS::TRAIN
{
// Causal reference for one stationary placement. Only exact tag
// registrations may create, update or renew it. No vehicle input.
class CameraEpoch
{
public:
  explicit CameraEpoch(const Scene& scene) : m_scene(scene) {}
  bool Observe(int64_t ns, const Lens& lens, const cv::Mat& luma, bool persistent = false);
  std::optional<Lens> Project(int64_t ns,
                              const Lens& intrinsics,
                              const cv::Mat& luma,
                              double& shift);
  int64_t Stamp() const { return m_stamp; }
  const Lens& Estimate() const { return m_estimate; }

private:
  const Scene& m_scene;
  cv::Mat m_mask;
  void Clear();
  int m_count{};
  int64_t m_stamp{};
  Lens m_estimate;
  Lens m_origin;
  FixedMount m_guard;
  cv::Size m_size;
};
} // namespace OASIS::TRAIN
