/*
 *  Copyright (C) 2025-2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */
#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <oasis_mp/MediaPipe.h>

namespace oasis_perception
{
// Normalized image coordinates in each model's index order. Each optional
// part is empty when missing. Hands use anatomical left and right.
struct Person
{
  std::array<oasis_mp::Point, 33> body;
  std::vector<oasis_mp::Point> face;
  std::vector<oasis_mp::Point> leftHand;
  std::vector<oasis_mp::Point> rightHand;
};

// Execution device for the body and the three independent detail crops
enum class PoseBackend
{
  CPU,
  GPU,
  GPU_BODY_CPU_DETAILS
};

class PoseLandmarker
{
public:
  PoseLandmarker(const std::string& directory,
                 const std::string& model,
                 int people,
                 PoseBackend backend);
  std::vector<Person> Detect(oasis_mp::Image image, int64_t timestampMs);

private:
  std::unique_ptr<oasis_mp::Detector, decltype(&oasis_mp::OasisMpDestroy)> m_detector;
  const bool m_split;
  int64_t m_lastTimeMs{-1};
};
} // namespace oasis_perception
