/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "neural.hpp"
#include "world/packing.hpp"

namespace OASIS::CONES
{
// Geometry and pooled latent appearance, independent of camera names,
// absolute coordinates and proposal order. Shared by fitting and serving.
using Descriptor = std::array<float, 16>;
class Correspondence
{
public:
  static std::optional<Correspondence> Load(std::istream& stream);
  const std::string& Id() const { return id; }
  double Score(const Descriptor& input) const;

private:
  std::string id;
  std::array<Descriptor, 8> weights;
  std::array<float, 8> bias, output;
  float intercept{};
};

struct Hypothesis
{
  cv::Vec3d position; // T0 metres, unconditioned ray intersection
  std::vector<size_t> rays; // Indices into the original observations
  Descriptor descriptor{}; // Normalized correspondence features
  double existence{}, match{}, utility{}; // Network logits and packing score
};

struct Association
{
  std::vector<Hypothesis> candidates; // Includes unselected feasible groups
  WORLD::Packing selected; // Indices into candidates and utility bounds
  bool truncated{}; // Generation budget exhausted, gap for retained graph only
};

// Project an observation's pose covariance through a fixed T0 point
cv::Matx22d RegistrationNoise(const Exposure& s, cv::Vec3d point);
std::optional<cv::Point2d> Project(const Exposure& s, cv::Vec3d point);

// Null correspondence runs the geometric ablation on identical proposals.
// Priors are validated locations, never extra measurements.
Association Associate(std::span<const Observation> rays,
                      const NeuralModel& net,
                      const Correspondence* correspondence,
                      std::span<const cv::Vec3d> priors = {},
                      std::span<const size_t> anchors = {});
} // namespace OASIS::CONES
