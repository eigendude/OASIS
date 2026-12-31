/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "vision.hpp"

#include <memory>
#include <string_view>

namespace OASIS::TRAIN
{
// Borrow packed BGR or a limited-range NV12 pair with a shared stride.
// Use the original image height (excluding the chroma rows).
cv::Mat FlowPixels(std::string_view encoding,
                   int width,
                   int height,
                   size_t stride,
                   const std::vector<uint8_t>& data);
cv::Mat FlowLuma(const cv::Mat& pixels);

// One independent image, with the original calibration and measured peaks
struct FlowFrame
{
  OpticalEvent event; // Camera bit, exposure ns, search results in metres
  Lens lens; // Native image grid and T0 registration
  int64_t generation{}, revision{}; // Registration epoch and map identity
  int64_t poseNs{}; // Original pose support ns, including fixed mount reuse
  cv::Mat gray; // Immutable full resolution CV_8UC1
  std::shared_ptr<const void> owner{}; // Keeps a borrowed NV12 Y plane alive
};

struct FlowResult
{
  const char* status{"miss"}; // Reason for withholding motion, or tracked
  bool located{}; // A single resolved absolute mode on this frame
  cv::Point2d shift{}, camera{}, tangent{}; // Raw and pose shifts px, px/m
  // Tracked pairs only. Position in m combines the current stripe with
  // the prior stripe transported by observed displacement. No recursion.
  double position{}, weight{}; // Wrapped chainage and flow fraction [0,1]
  // Conservative scale matrix for position, displacement and speed.
  // Units per axis are m, m, m/s. No absolute calibration implied.
  cv::Matx33d envelope{};
  double scatter{}; // Median inlier residual magnitude in pixels
  // Native x,y before and after, forward error and round trip in pixels
  std::vector<std::array<float, 6>> matches;
};

// Each update uses only this camera. Missing support breaks continuity.
class BoxcarFlow
{
public:
  explicit BoxcarFlow(const Scene& scene) : m_scene(scene), m_projection(scene, {}) {}
  void Reset() { m_previous.reset(); }
  // Populate the optional LK fields only for a supported pair
  FlowResult Update(FlowFrame& frame);

private:
  const Scene& m_scene;
  Vision m_projection;
  std::optional<FlowFrame> m_previous;
};
} // namespace OASIS::TRAIN
