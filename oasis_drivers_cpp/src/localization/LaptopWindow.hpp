/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "Laptop.hpp"

#include <map>
#include <vector>

namespace OASIS::Laptop
{
// Only comparable within one host, camera calibration, map and clock epoch
struct Observation
{
  Pose camera; // Exposure in T0, full marginal including shared effects
  Stamp available{}; // Earliest local delivery, Unix ns
  uint64_t epoch{}; // Nonzero joint sensor and reference identity
  using Corner = Eigen::Vector2d;
  std::map<int, Corner> pixels; // Stable reference corner key to rectified pixels
  std::vector<Eigen::Matrix<double, 6, 1>> shared; // Ordered common columns, m and rad
};

// Gravity and integrated gyro only. The heading is relative to startup.
// No absolute position, world frame or stationary decision is implied.
class RelativeAttitude
{
public:
  std::optional<R> Update(Stamp t, const V& force, const V& rate);

private:
  Stamp m_time{};
  R m_rotation = R::Identity();
};

struct WindowOptions
{
  bool corrections{}; // Apply only corroborated quiet updates
  bool gyro{true}, force{true}, hinge{true}; // Independent replay ablations
  bool regression{true}; // Fit velocity from a window rather than a single anchor
  bool adaptive{}; // Prefer the latest hinge anchor during articulation
  Stamp encoderDelay{}; // Sensitivity scenario only, ns of causal lookback
};

// Diagnostic bits can coexist. Unsupported means no published state.
enum MotionFlag : uint32_t
{
  QuietIMU = 1,
  QuietVision = 2,
  Confirmed = 4,
  Translating = 8,
  Articulating = 16,
  Rotating = 32,
  Ambiguous = 64,
  Unsupported = 128,
  Rejected = 256,
  ConstantSpeed = 512,
  SingleAnchor = 1024
};

// Candidate veto fields are separate from the original RestVeto mask.
enum WindowVeto : uint32_t
{
  ShortHistory = 1,
  HingeTravel = 2,
  HingeTurn = 4,
  ImageTravel = 8,
  PanelChange = 16,
  Inconsistent = 32,
  MotionEvidence = 64,
  DetectorMoving = 128,
  Dwell = 256,
  GyroMotion = 512,
  ForceMotion = 1024,
  MissingReferences = 2048
};

struct Solution
{
  State pose; // Position, velocity, rotations and marginal envelopes
  V acceleration = V::Zero(); // Hinge acceleration in T0, m/s^2
  V velocityError = V::Zero(); // Conditional component allowances in m/s
  Stamp available{}; // Last visual delivery used, Unix ns
  uint32_t flags{}; // MotionFlag evidence, distinct from corrections
  double relativeSpeed{}, relativeRate{}; // Window endpoint bounds in m/s and rad/s
  double pixelRate{}; // Largest median matched image displacement per window, px/s
};

// Visualization-only fixed-lag local linear smoother. Reuse Tracker for source
// validation, exposure bracketing, geometry and strict withdrawal. No
// propagated legacy pose or rest decision enters the window objective.
class Window
{
public:
  explicit Window(Calibration calibration, WindowOptions options = {});
  void Reset();
  bool Observe(const Observation& fix);
  std::optional<Solution> Update(const Frame& sample, Stamp receipt);
  // Re-evaluate on visual arrival without advancing an IMU or learning twice.
  std::optional<Solution> Corrected();
  uint32_t Flags() const { return m_flags; }
  uint64_t Generation() const { return m_support.Generation(); }

private:
  struct Step
  {
    Stamp time{}; // Unix ns
    R turn = R::Identity(); // Integrated body to initial axes
    V speed = V::Zero(), position = V::Zero(); // Inertial primitives in initial axes
    double angle{}; // Corrected opening in rad
  };
  struct Knot
  {
    Observation fix; // Unmodified marginal and image witness
    Pose base; // Disarticulated visual observation
    Step step; // Interpolated inertial primitives at exposure
    double intercept{}, slope{}, attitude{}; // Fixed final linearization weights
  };
  std::optional<Solution> Predict(double learnSeconds);
  Step At(Stamp time) const;
  void Fit();
  void ClearVisual();
  Calibration m_c;
  WindowOptions m_options;
  Tracker m_support;
  Localization::ZuptDetector m_detector;
  std::deque<Step> m_steps;
  std::deque<Knot> m_knots;
  Stamp m_origin{}, m_lastMotion{}, m_receipt{}, m_lastVisual{}, m_lastAngle{};
  uint64_t m_epoch{};
  V m_gravity = V::Zero(), m_oldRate = V::Zero(), m_ba = V::Zero(), m_bg = V::Zero();
  Pose m_anchor;
  V m_linear = V::Zero(), m_rateBody = V::Zero(), m_specific = V::Zero(); // Hinge, gyro and IMU
  bool m_quiet{}, m_rateValid{}; // Inertial detector and angle difference
  bool m_fitted{}; // Multi-frame regression accepted
  V m_velocity = V::Zero(), m_slopeError = V::Zero();
  uint32_t m_flags{Unsupported}, m_visualFlags{}, m_veto{ShortHistory};
  double m_speed{}, m_rate{}, m_pixelRate{}, m_lidRate{}, m_angle{};
};
} // namespace OASIS::Laptop
