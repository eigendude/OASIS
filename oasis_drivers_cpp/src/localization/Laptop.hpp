/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once
#include "ZuptDetector.hpp"

#include <cstdint>
#include <deque>
#include <optional>

#include <Eigen/Geometry>

namespace OASIS::Laptop
{
using V = Eigen::Vector3d;
using R = Eigen::Matrix3d;
using Cov = Eigen::Matrix<double, 6, 6>;
using Stamp = int64_t; // Unix ns, never converted to floating-point before differencing

// Transport a pose marginal from one point to another in T0 metres
Cov Transport(const Cov& covariance, const V& offset);
R Hinge(double opening);
R Turn(const V& rotationVector);

struct Calibration
{
  V lens{0, .2104, 0}; // Panel to optical centre, panel metres from hinge
  V lever = V::Zero(); // Hinge to IMU in base metres
  R mount = R::Identity(); // Base from sensor axes
  R optical = V(-1, -1, 1).asDiagonal(); // Panel from optical axes
  double zero{}; // Additive mechanical zero correction, rad
  double angleError{}; // Opening uncertainty scale, rad
  double accelError{}, gyroError{}; // Drift allowances, m/s^2 and rad/s
  double syncError{}; // Relative sensor/exposure timing allowance, s
  double restSpeed{}, restRate{}; // Observable quiet limits, m/s and rad/s
  Localization::ZuptDetectorConfig detector{}; // Gravity-free evidence in SI
};

struct Frame
{
  Stamp time{}, lidTime{}; // Paired IMU and most recent angle, Unix ns
  V force = V::Zero(), gyro = V::Zero(); // Sensor specific force m/s^2 and rate rad/s
  double opening{}; // Raw encoder angle from closed, rad
};

struct Pose
{
  Stamp time{}; // Exposure or predicted state in Unix ns
  V p = V::Zero(); // Origin in T0 metres
  R r = R::Identity(); // T0 from local
  Cov cov = Cov::Zero(); // Fixed axes, translation then rotation
};

// Nonexclusive rejections in the original visual and inertial rest gate.
// When a pose is missing, classify support loss separately.
enum RestVeto : uint32_t
{
  FewFixes = 1,
  ShortSpan = 2,
  PairTravel = 4,
  PairTurn = 8,
  HistoryTravel = 16,
  HistoryTurn = 32,
  OldExposure = 64,
  InertialMoving = 128,
  NoWitness = 256,
  GyroAboveEntry = 512,
  ForceAboveEntry = 1024
};

struct State
{
  Pose base, optical; // Hinge and camera estimates including uncertainty
  R panel = R::Identity(); // Panel to T0, same origin as base
  Stamp visual{}, lid{}; // Actual sensor support, Unix ns
  double opening{}, rate{}; // Corrected opening, rad and rad/s
  uint32_t veto{}; // RestVeto bits, including counterfactual age and entry checks
  bool inertialQuiet{}; // Detector alone cannot certify rest
  bool rateValid{}, rest{}; // Finite difference available and corroborated rest
  V velocity = V::Zero(), omega = V::Zero(); // T0 m/s and base rad/s
  V ba = V::Zero(), bg = V::Zero(); // Base bias estimates in m/s^2 and rad/s
  V linear = V::Zero(); // Gravity-free acceleration at IMU, base m/s^2
};

// Fixed-lag visual anchoring. A single pose is the absolute reference.
// Reintegrate each increment once after the actual exposure, never arrival.
class Tracker
{
public:
  explicit Tracker(Calibration calibration, bool useZupt = true);
  void Reset();
  bool Observe(const Pose& camera);
  std::optional<State> Update(Frame sample);
  // Exposure-time hinge pose before propagation, valid until the next update
  const Pose* Anchor() const { return m_fixes.empty() ? nullptr : &m_fixes.back(); }
  uint64_t Generation() const { return m_generation; }

private:
  void ClearFix();
  void Advance(State& s, const Frame& f);
  Calibration m_c;
  bool m_useZupt{}; // Disable quiet corrections for paired replay comparisons
  Localization::ZuptDetector m_detector;
  std::deque<Frame> m_frames;
  std::deque<Pose> m_fixes;
  std::optional<State> m_state;
  Stamp m_lastQuiet{}, m_lastLid{}, m_detectorOrigin{};
  double m_angle{}, m_rate{};
  bool m_rateValid{};
  V m_ba = V::Zero(), m_bg = V::Zero();
  uint64_t m_generation{1};
};
} // namespace OASIS::Laptop
