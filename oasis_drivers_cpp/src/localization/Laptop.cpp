/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "Laptop.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include <Eigen/Cholesky>

namespace OASIS::Laptop
{
namespace
{
constexpr double pi = std::numbers::pi;
// Conventional gravity in SI. Local gravity and scale remain systematic.
const V up(0, 0, 9.80665);
// Three 15 Hz visual periods, one 10 Hz angle period and two 50 Hz IMU ticks
constexpr Stamp visualLimit = 200000000, angleLimit = 100000000, imuLimit = 40000000;
double Seconds(Stamp interval)
{
  return interval * 1e-9;
}
} // namespace
R Hinge(double opening)
{
  return Eigen::AngleAxisd(pi / 2 - opening, V::UnitX()).toRotationMatrix();
}
R Turn(const V& v)
{
  if (v.isZero())
    return R::Identity();
  return Eigen::AngleAxisd(v.norm(), v.normalized()).toRotationMatrix();
}
static bool Rotation(const R& r)
{
  return r.allFinite() && r.determinant() > 0 && (r.transpose() * r - R::Identity()).norm() < 1e-7;
}
Cov Transport(const Cov& cov, const V& arm)
{
  Cov j = Cov::Identity();
  j.block<3, 3>(0, 3) << 0, arm.z(), -arm.y(), -arm.z(), 0, arm.x(), arm.y(), -arm.x(), 0;
  return j * cov * j.transpose();
}
namespace
{
double Spread(const Pose& p, int start)
{
  return std::sqrt(std::max(0., p.cov.diagonal().segment<3>(start).sum()));
}
} // namespace

Tracker::Tracker(Calibration c, bool useZupt) : m_c(c), m_useZupt(useZupt), m_detector(c.detector)
{
  const auto& d = c.detector;
  for (double v :
       {c.angleError, c.accelError, c.gyroError, c.syncError, c.restSpeed, c.restRate,
        d.gyro_enter_threshold_rads, d.gyro_exit_threshold_rads, d.accel_enter_threshold_mps2,
        d.accel_exit_threshold_mps2, d.min_stationary_sec, d.min_moving_sec,
        d.stationary_linear_velocity_sigma_mps, d.stationary_angular_velocity_sigma_rads,
        d.moving_linear_variance_mps2, d.moving_angular_variance_rads2})
    if (!std::isfinite(v) || v <= 0)
      throw std::invalid_argument("Missing laptop calibration");
  if (!Rotation(c.mount) || !Rotation(c.optical) || !c.lens.allFinite() || !c.lever.allFinite() ||
      !std::isfinite(c.zero) || d.gyro_enter_threshold_rads >= d.gyro_exit_threshold_rads ||
      d.accel_enter_threshold_mps2 >= d.accel_exit_threshold_mps2 ||
      d.moving_linear_variance_mps2 <= std::pow(d.stationary_linear_velocity_sigma_mps, 2) ||
      d.moving_angular_variance_rads2 <= std::pow(d.stationary_angular_velocity_sigma_rads, 2))
    throw std::invalid_argument("Invalid laptop geometry or thresholds");
}

void Tracker::ClearFix()
{
  m_detector = Localization::ZuptDetector(m_c.detector);
  m_state.reset();
  m_fixes.clear();
  m_lastQuiet = 0;
  m_detectorOrigin = 0;
  ++m_generation;
}
void Tracker::Reset()
{
  ClearFix();
  m_frames.clear();
  m_lastLid = 0;
  m_rateValid = false;
  m_ba.setZero();
  m_bg.setZero();
}

bool Tracker::Observe(const Pose& camera)
{
  // Never resolve contradictory copies by order of arrival
  if (!m_fixes.empty() && camera.time == m_fixes.back().time)
  {
    ClearFix();
    return false;
  }
  if (m_frames.empty() || camera.time < m_frames.front().time ||
      camera.time > m_frames.back().time || m_frames.back().time - camera.time > visualLimit ||
      (!m_fixes.empty() && camera.time <= m_fixes.back().time))
    return false;
  if (!Rotation(camera.r) || !camera.p.allFinite() || !camera.cov.allFinite() ||
      !camera.cov.isApprox(camera.cov.transpose()) || camera.cov.llt().info() != Eigen::Success)
  {
    ClearFix();
    return false;
  }
  const auto at = std::upper_bound(m_frames.begin(), m_frames.end(), camera.time,
                                   [](Stamp t, const Frame& f) { return t < f.time; });
  const auto& prev = *std::prev(at);
  if (camera.time - prev.lidTime > angleLimit)
    return false;
  double a = prev.opening;
  // Bracket the exposure using actual lid stamps, not repeated IMU samples
  auto next =
      std::find_if(at, m_frames.end(), [&](const auto& f) { return f.lidTime > prev.lidTime; });
  if (next != m_frames.end() && next->lidTime > camera.time &&
      next->lidTime - prev.lidTime <= angleLimit)
    a += (next->opening - a) * double(camera.time - prev.lidTime) / (next->lidTime - prev.lidTime);
  State s;
  s.visual = camera.time;
  s.opening = a;
  s.lid = prev.lidTime;
  s.optical = camera;
  s.panel = camera.r * m_c.optical.transpose();
  const V arm = s.panel * m_c.lens;
  auto& b = s.base;
  b.time = camera.time;
  b.r = s.panel * Hinge(a).transpose();
  b.p = camera.p - arm;
  b.cov = Transport(camera.cov, -arm);
  b.cov.block<3, 3>(3, 3) += std::pow(m_c.angleError, 2) * b.r.col(0) * b.r.col(0).transpose();
  s.omega = prev.gyro - m_bg;
  if (!m_fixes.empty())
  {
    const auto& last = m_fixes.back();
    const double dt = Seconds(b.time - last.time);
    // Disjoint support or a jump larger than the laptop footprint or a
    // quarter-turn is a new localization interval, never a velocity.
    if (b.time - last.time > visualLimit || (b.p - last.p).norm() > .313 ||
        Eigen::AngleAxisd(last.r.transpose() * b.r).angle() > pi / 2)
      ClearFix();
    else
      s.velocity = (b.p - last.p) / dt;
  }
  m_fixes.push_back(b);
  // Keep half a second of independent visual exposures
  while (m_fixes.size() > 1 && (b.time - m_fixes.front().time > 500000000 || m_fixes.size() > 32))
    m_fixes.pop_front();
  m_lastQuiet = 0;
  const auto& first = m_fixes.front();
  const double span = Seconds(b.time - first.time);
  // Evaluate every applicable veto even if another one already failed.
  // Distinct failures overlap. A single fix has no pair statistic.
  if (m_fixes.size() < 4)
    s.veto |= FewFixes;
  if (span < .2)
    s.veto |= ShortSpan;
  if (m_fixes.size() >= 2)
  {
    auto reject = [&](const Pose& a, const Pose& z, double interval, uint32_t travel, uint32_t turn)
    {
      if ((z.p - a.p).norm() + Spread(a, 0) + Spread(z, 0) > interval * m_c.restSpeed)
        s.veto |= travel;
      if (Eigen::AngleAxisd(a.r.transpose() * z.r).angle() + Spread(a, 3) + Spread(z, 3) >
          interval * m_c.restRate)
        s.veto |= turn;
    };
    const auto& last = m_fixes[m_fixes.size() - 2];
    reject(last, b, Seconds(b.time - last.time), PairTravel, PairTurn);
    for (const auto& fix : m_fixes)
      reject(first, fix, span, HistoryTravel, HistoryTurn);
  }
  if (!s.veto)
    m_lastQuiet = b.time;
  m_state = s;
  for (auto it = at; it != m_frames.end(); ++it)
    Advance(*m_state, *it);
  return true;
}

void Tracker::Advance(State& s, const Frame& f)
{
  auto& b = s.base;
  const double dt = Seconds(f.time - b.time);
  const V w = f.gyro - m_bg;
  const V alpha = (w - s.omega) / dt;
  const R mid = b.r * Turn((s.omega + w) * (.25 * dt));
  b.r = b.r * Turn((s.omega + w) * (.5 * dt));
  s.omega = w;
  const V force = f.force - m_ba;
  s.linear = force - b.r.transpose() * up;
  const V acceleration = mid * (force - alpha.cross(m_c.lever) - w.cross(w.cross(m_c.lever))) - up;
  b.p += dt * s.velocity + (.5 * dt * dt) * acceleration;
  s.velocity += dt * acceleration;
  b.time = f.time;
  s.opening = f.opening;
  s.lid = f.lidTime;
  s.panel = b.r * Hinge(s.opening);
  s.optical.time = f.time;
  s.optical.r = s.panel * m_c.optical;
  s.optical.p = b.p + s.panel * m_c.lens;
}

std::optional<State> Tracker::Update(Frame f)
{
  f.opening += m_c.zero;
  if (f.time <= 0 || f.lidTime <= 0 || f.lidTime > f.time || f.time - f.lidTime > angleLimit ||
      !f.gyro.allFinite() || !f.force.allFinite() || !(f.opening >= 0 && f.opening <= pi) ||
      f.lidTime < m_lastLid || (f.lidTime == m_lastLid && f.opening != m_angle) ||
      (!m_frames.empty() && f.time <= m_frames.back().time))
  {
    Reset();
    return {};
  }
  if (!m_frames.empty() && f.time - m_frames.back().time > imuLimit)
    Reset();
  if (f.lidTime != m_lastLid)
  {
    m_rateValid = m_lastLid > 0 && f.lidTime - m_lastLid <= angleLimit;
    m_rate = m_rateValid ? (f.opening - m_angle) / Seconds(f.lidTime - m_lastLid) : 0;
    m_angle = f.opening;
    m_lastLid = f.lidTime;
  }
  f.force = m_c.mount * f.force;
  f.gyro = m_c.mount * f.gyro;
  m_frames.push_back(f);
  while (m_frames.size() > 512 || f.time - m_frames.front().time > visualLimit + angleLimit)
    m_frames.pop_front();
  if (!m_state)
    return {};
  if (f.time - m_state->visual > visualLimit)
  {
    ClearFix();
    return {};
  }
  auto& s = *m_state;
  const double dt = Seconds(f.time - s.base.time);
  Advance(s, f);
  s.rate = m_rate;
  s.rateValid = m_rateValid;
  const auto& w = s.omega;
  const auto& l = s.linear;
  // Use elapsed ns before conversion. Epoch seconds lose sub-tick dwell.
  if (!m_detectorOrigin)
    m_detectorOrigin = f.time;
  auto decision = m_detector.Update(Seconds(f.time - m_detectorOrigin), {w.x(), w.y(), w.z()},
                                    {l.x(), l.y(), l.z()});
  // Never hold the visual rest witness beyond two nominal camera periods
  s.inertialQuiet = decision && decision->stationary;
  s.rest = m_useZupt && s.inertialQuiet && m_lastQuiet > 0 && f.time - m_lastQuiet <= 135000000;
  if (s.rest)
  {
    s.velocity.setZero();
    // Bias learning over ten quiet dwells. Only the component parallel
    // to gravity is observable here without confusing tilt and bias.
    // Exit hysteresis can retain the flag on the first shock. Never
    // learn or align from a sample that fails the quiet entry test.
    const bool learn = w.norm() <= m_c.detector.gyro_enter_threshold_rads &&
                       l.norm() <= m_c.detector.accel_enter_threshold_mps2;
    const double gain = learn ? -std::expm1(-dt / (10 * m_c.detector.min_stationary_sec)) : 0.;
    const V vertical = s.base.r.transpose() * V::UnitZ();
    m_bg += gain * w;
    m_ba += gain * vertical.dot(l) * vertical;
    // Gravity corrects roll and pitch only during corroborated quiet
    if (learn && (f.force - m_ba).norm() > 0)
    {
      const auto correction = (s.base.r * (f.force - m_ba).normalized()).cross(V::UnitZ()).eval();
      s.base.r = Turn(correction * std::min(1., dt / m_c.detector.min_stationary_sec)) * s.base.r;
      s.panel = s.base.r * Hinge(s.opening);
      s.optical.r = s.panel * m_c.optical;
      s.optical.p = s.base.p + s.panel * m_c.lens;
    }
  }
  s.ba = m_ba;
  s.bg = m_bg;
  State out = s;
  if (f.time - s.visual > 135000000)
    out.veto |= OldExposure;
  if (!m_lastQuiet)
    out.veto |= NoWitness;
  if (!s.inertialQuiet)
    out.veto |= InertialMoving;
  if (w.norm() > m_c.detector.gyro_enter_threshold_rads)
    out.veto |= GyroAboveEntry;
  if (l.norm() > m_c.detector.accel_enter_threshold_mps2)
    out.veto |= ForceAboveEntry;
  // Propagate the shared visual position and finite-difference velocity
  // jointly. Bound the previous pose by a sum of two PSD contributions
  // (Cauchy), never treat reuse of the newest pose as a second fix.
  const double t = Seconds(f.time - s.visual);
  auto& cov = out.base.cov;
  if (m_fixes.size() > 1)
  {
    const auto& old = m_fixes[m_fixes.size() - 2];
    const double u = t / Seconds(s.visual - old.time);
    Cov j = Cov::Identity();
    j.topLeftCorner<3, 3>() *= 1 + u;
    cov = ((1 + u) * j * cov * j.transpose()).eval();
    cov.topLeftCorner<3, 3>() += u * (1 + u) * old.cov.topLeftCorner<3, 3>();
  }
  // Conditional scenario envelope. Keep unobserved startup velocity and
  // common bias, timing and gravity projection terms coherent over the gap.
  const double rotation = m_c.gyroError * t + w.norm() * m_c.syncError;
  const double travel = s.velocity.norm() * m_c.syncError +
                        (m_fixes.size() == 1 ? m_c.restSpeed * t : 0) +
                        .5 * t * t * (m_c.accelError + up.norm() * (rotation + Spread(s.base, 3)));
  cov.diagonal().head<3>().array() += travel * travel;
  cov.diagonal().tail<3>().array() += rotation * rotation;
  out.optical.cov = Transport(cov, out.optical.p - out.base.p);
  // Shared angle and its rate are not independent camera observations
  const double hinge =
      m_c.angleError + std::abs(m_rate) * (m_c.syncError + Seconds(f.time - f.lidTime));
  out.optical.cov.diagonal().tail<3>().array() += hinge * hinge;
  out.optical.cov.diagonal().head<3>().array() += std::pow(m_c.lens.norm() * hinge, 2);
  return out;
}
} // namespace OASIS::Laptop
