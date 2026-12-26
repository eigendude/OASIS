/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "vision.hpp"

#include <span>

namespace OASIS::TRAIN
{
// WORLD pose covariance in metres and radians with positive marginal variances
bool ValidCovariance(const cv::Matx<double, 6, 6>& covariance);

// One frozen optical-Z field. All values in mm except the return class.
struct BackgroundRay
{
  enum class Class
  {
    Unknown,
    Sparse,
    Variable,
    Stable,
    Masked
  };
  uint16_t z{}, mad{};
  Class kind{Class::Unknown};
};
struct DepthSupport
{
  // Counts on distinct projected pixels, never independent sample sizes
  int rays{}, hidden{}, missing{}, foreground{}, emerging{}, inconsistent{};
  int staticMatch{}, unstable{}, unexpected{}, infrared{}, roof{}, side{}, end{};
  double residual{}; // Mean absolute supported Z residual, m
};
struct DepthMode
{
  Peak peak;
  DepthSupport support;
};
struct DepthPair
{
  DepthMode first, rival; // Spatially separated modes, zero score if absent
};
struct DepthScan
{
  DepthPair cluster, mesh, changed, visible, hybrid, assisted;
  std::vector<cv::Vec3d> objects; // Independent component centers in J1 metres
};

// Build once per camera epoch from pre-test images. Never adapts to a stop.
// Pass a nonzero mask over parked equipment or unresolved foreground.
class MetricSurvey
{
public:
  MetricSurvey(const Scene& scene,
               const Lens& lens,
               std::span<const cv::Mat> frames,
               const cv::Mat& mask = {},
               std::span<const cv::Mat> infrared = {});
  // Explicit, frozen registered-depth reference for the depth worker
  static std::unique_ptr<MetricSurvey> Load(const Scene& scene, const std::string& file);
  // Only pair IR at identical timestamps on the same distorted native grid
  DepthScan Measure(const cv::Mat& depth, const cv::Mat& infrared = {}) const;
  static BackgroundRay Reference(std::span<const uint16_t> samples);
  bool Compatible(const Lens& lens) const;
  static DepthSupport Classify(const BackgroundRay& background, int expected, int measured);

private:
  struct Ray
  {
    int x, y, z; // Pixel and rendered optical Z in mm
    int surface; // 0 end, 1 side, 2 roof
    BackgroundRay background;
    double ir{}, spread{};
  };
  struct Model
  {
    double s; // Rear chainage in m
    cv::Vec3d center; // J1, m
    double shared; // Propagated common registration scale, m
    std::vector<Ray> rays;
  };
  cv::Size m_size;
  double m_length;
  Lens m_lens;
  std::vector<Model> m_models;
  std::vector<BackgroundRay> m_background;
  cv::Mat m_directions;
};
} // namespace OASIS::TRAIN
