/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "LaptopWindow.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace OASIS::Laptop
{
namespace
{
// Three camera periods, two minimum-rate IMU periods and one encoder period
constexpr Stamp cameraLease = 200000000, imuLease = 40000000, lidLease = 100000000;
// Keep at most one second of primitives for delayed corrections
constexpr Stamp lag = 1000000000;
constexpr double gravity = 9.80665;

double Seconds(Stamp ns)
{
  return ns * 1e-9;
}
V Log(const R& rotation)
{
  const Eigen::AngleAxisd a(rotation);
  return a.angle() * a.axis();
}

double Median(std::vector<double>& values)
{
  const auto mid = values.begin() + values.size() / 2;
  std::nth_element(values.begin(), mid, values.end());
  return *mid;
}

// A matched corner displacement cancels a constant image and landmark
// offset. A changing support set or missing survey basis cannot prove rest.
double PixelTravel(const Observation& a, const Observation& b)
{
  std::vector<double> displacement;
  for (const auto& [key, p] : a.pixels)
  {
    const auto i = b.pixels.find(key);
    if (i != b.pixels.end())
      displacement.push_back((i->second - p).norm());
  }
  // Require at least three complete printed markers' worth of support
  if (displacement.size() < 12)
    return std::numeric_limits<double>::infinity();
  return Median(displacement);
}

// Common modes are already inside the marginal. Transport both endpoints
// to the hinge before differencing each *same* survey perturbation.
V SharedDelta(const Observation& a,
              const Observation& b,
              const Pose& first,
              const Pose& last,
              double angleError)
{
  if (a.shared.empty() || a.shared.size() != b.shared.size())
    return V::Constant(std::numeric_limits<double>::infinity());
  double p = 0, r = 0;
  for (size_t i = 0; i < a.shared.size(); ++i)
  {
    const auto& x = a.shared[i];
    const auto& y = b.shared[i];
    const V shiftA = x.head<3>() + x.tail<3>().cross(first.p - a.camera.p);
    const V shiftB = y.head<3>() + y.tail<3>().cross(last.p - b.camera.p);
    p += (shiftB - shiftA).squaredNorm();
    r += (y.tail<3>() - x.tail<3>()).squaredNorm();
  }
  // A fixed encoder zero acts along the instantaneous hinge axis
  r += angleError * angleError * (last.r.col(0) - first.r.col(0)).squaredNorm();
  return {std::sqrt(p), std::sqrt(r), 0};
}
} // namespace

std::optional<R> RelativeAttitude::Update(Stamp t, const V& force, const V& rate)
{
  if (!force.allFinite() || !rate.allFinite() || t <= 0 || t <= m_time)
  {
    m_time = 0;
    return {};
  }
  const bool level = std::abs(force.norm() - gravity) < .3;
  if (!m_time || t - m_time > imuLease)
  {
    if (!level)
      return {};
    // Zero heading is local to this uninterrupted acquisition. In the
    // model, X runs along the hinge and Y points up at a level desk.
    m_rotation =
        Eigen::Quaterniond::FromTwoVectors(force.normalized(), V::UnitY()).toRotationMatrix();
    m_rotation = Turn(V::UnitX() * (std::numbers::pi / 2.)) * m_rotation;
  }
  else
  {
    const double dt = Seconds(t - m_time);
    m_rotation = m_rotation * Turn(rate * dt);
    if (level)
    {
      const V tilt = (m_rotation * force.normalized()).cross(V::UnitZ());
      m_rotation = Turn(-std::expm1(-dt / .6) * tilt) * m_rotation;
    }
  }
  m_time = t;
  return m_rotation;
}

Window::Window(Calibration calibration, WindowOptions options)
  : m_c(std::move(calibration)), m_options(options), m_support(m_c, false), m_detector(m_c.detector)
{
  if (options.encoderDelay < 0 || options.encoderDelay > cameraLease)
    throw std::invalid_argument("Invalid encoder delay");
}

void Window::ClearVisual()
{
  m_knots.clear();
  m_fitted = false;
  m_visualFlags = 0;
  m_veto = ShortHistory;
  m_flags = Unsupported;
  m_velocity.setZero();
  m_slopeError.setZero();
  m_speed = m_rate = m_pixelRate = 0;
}

void Window::Reset()
{
  ClearVisual();
  m_support.Reset();
  m_steps.clear();
  m_detector = Localization::ZuptDetector(m_c.detector);
  m_epoch = 0;
  m_origin = m_lastMotion = m_receipt = m_lastVisual = m_lastAngle = 0;
  m_angle = m_lidRate = 0;
  m_ba.setZero();
  m_bg.setZero();
  m_oldRate.setZero();
  m_quiet = m_rateValid = false;
}

Window::Step Window::At(Stamp t) const
{
  const auto next = std::lower_bound(m_steps.begin(), m_steps.end(), t,
                                     [](const Step& s, Stamp time) { return s.time < time; });
  if (next == m_steps.end())
    return m_steps.back();
  if (next == m_steps.begin() || next->time == t)
    return *next;
  const auto& prev = *std::prev(next);
  const double u = double(t - prev.time) / double(next->time - prev.time);
  return {t, prev.turn * Turn(u * Log(prev.turn.transpose() * next->turn)),
          prev.speed + u * (next->speed - prev.speed),
          prev.position + u * (next->position - prev.position),
          prev.angle + u * (next->angle - prev.angle)};
}

bool Window::Observe(const Observation& o)
{
  const auto t = o.camera.time;
  if (!o.epoch || (m_epoch && m_epoch != o.epoch) || t <= m_lastVisual || o.available < t ||
      o.available < m_receipt || !o.camera.p.allFinite() || !o.camera.r.allFinite() ||
      !o.camera.cov.allFinite() ||
      std::any_of(
          o.pixels.begin(), o.pixels.end(), [](const auto& p) { return !p.second.allFinite(); }) ||
      std::any_of(o.shared.begin(), o.shared.end(), [](const auto& v) { return !v.allFinite(); }))
  {
    Reset();
    return false;
  }
  m_lastVisual = t;
  m_epoch = o.epoch;
  m_receipt = o.available;
  if (m_steps.empty() || t < m_steps.front().time || t > m_steps.back().time ||
      o.available - t > cameraLease)
    return false;
  if (!m_knots.empty() && t - m_knots.back().base.time > cameraLease)
    ClearVisual();
  // Innovation at the hinge, not the moving lens. Reject isolated jumps
  // beyond 25 mm plus 0.3 m/s of motion. Reacquire only after expiry.
  const V hinge = o.camera.p - o.camera.r * m_c.optical.transpose() * m_c.lens;
  if (!m_knots.empty())
  {
    const auto& last = m_knots.back();
    const double dt = Seconds(t - last.base.time);
    if ((hinge - last.base.p).norm() > .025 + .30 * dt ||
        Log(last.fix.camera.r.transpose() * o.camera.r).norm() > .25 + dt * 3.)
    {
      m_veto |= Inconsistent;
      m_visualFlags = Rejected;
      m_flags = Rejected;
      m_lastMotion = o.available;
      return false;
    }
  }
  if (!m_support.Observe(o.camera))
  {
    ClearVisual();
    return false;
  }
  Knot point{o, *m_support.Anchor(), At(t)};
  // Use the same LAS bracket as the support tracker at the anchor.
  const R relative = point.base.r.transpose() * o.camera.r * m_c.optical.transpose();
  point.step.angle = std::numbers::pi / 2. - std::atan2(relative(2, 1), relative(1, 1));
  // Optional lag sensitivity. Only encoder data already available at this
  // update may be used, and the exposure time of the pose never moves.
  if (m_options.encoderDelay > 0)
  {
    const double a = At(t + m_options.encoderDelay).angle;
    point.base.r = o.camera.r * m_c.optical.transpose() * Hinge(a).transpose();
  }
  m_knots.push_back(std::move(point));
  // A 0.65 s witness resolves about 21 mm at the slower recorded lift speed
  while (m_knots.size() > 40 || t - m_knots.front().base.time > 650000000)
    m_knots.pop_front();
  Fit();
  return true;
}

void Window::Fit()
{
  const auto& last = m_knots.back();
  const auto& first = m_knots.front();
  const double span = Seconds(last.base.time - first.base.time);
  m_anchor = last.base;
  m_fitted = false;
  m_visualFlags = 0;
  m_veto = ShortHistory;
  m_speed = m_rate = m_pixelRate = 0;
  const R world = last.base.r * last.step.turn.transpose();
  struct Row
  {
    Knot* knot;
    double dt;
    V p;
    V rotation;
    double weight;
  };
  std::vector<Row> rows;
  // Local affine trajectory with the measured nonlinear displacement
  // removed. Solve for position and velocity at the latest exposure.
  // The inertial primitives are differences, never additional visual fixes.
  for (auto& knot : m_knots)
  {
    const double dt = Seconds(knot.base.time - last.base.time);
    if (last.base.time - knot.base.time > 300000000)
      continue;
    const V nonlinear = world * (knot.step.position - last.step.position - dt * last.step.speed);
    const auto delta =
        Log(last.base.r.transpose() * knot.base.r * knot.step.turn.transpose() * last.step.turn);
    rows.push_back({&knot, dt, knot.base.p - nonlinear, delta, 1.});
  }
  m_velocity.setZero();
  // A single fix provides no velocity evidence
  m_slopeError = V::Constant(.30);
  // Panel motion during the fit or since the last exposure can bias a
  // velocity fit through the delayed encoder. Keep all quiet witnesses.
  if (m_options.adaptive &&
      (std::abs(m_lidRate) > .08 || std::abs(m_angle + m_c.zero - last.step.angle) > .005 ||
       std::any_of(rows.begin(), rows.end(), [&](const auto& r)
                   { return std::abs(r.knot->step.angle - last.step.angle) > .005; })))
    m_visualFlags |= SingleAnchor;
  if (m_options.regression && !(m_visualFlags & SingleAnchor) && rows.size() >= 4 &&
      rows.front().dt <= -.12)
  {
    V shift = V::Zero();
    double weight = 0, variance = 0, mean = 0;
    // Three robust reweighting passes limit isolated optical excursions.
    // The floor is the quiet visual residual scale, not absolute accuracy.
    for (int pass = 0; pass < 4; ++pass)
    {
      double time = 0, second = 0;
      V sum = V::Zero(), rhs = V::Zero(), turn = V::Zero();
      weight = 0;
      for (const auto& r : rows)
      {
        weight += r.weight;
        time += r.weight * r.dt;
        second += r.weight * r.dt * r.dt;
        sum += r.weight * r.p;
        rhs += r.weight * r.dt * r.p;
        turn += r.weight * r.rotation;
      }
      variance = second - time * time / weight;
      if (variance <= 1e-12)
      {
        m_velocity.setZero();
        m_anchor = last.base;
        m_visualFlags |= Ambiguous;
        return;
      }
      mean = time / weight;
      m_velocity = (rhs - sum * (time / weight)) / variance;
      m_anchor.p = (sum - time * m_velocity) / weight;
      shift = turn / weight;
      V residual = V::Zero();
      for (auto& r : rows)
      {
        const V error = r.p - m_anchor.p - r.dt * m_velocity;
        residual = residual.cwiseMax(error.cwiseAbs());
        // Huber transition at 3 mm and 0.01 rad on relative poses
        if (pass < 3)
          r.weight = 1. / std::max({1., error.norm() / .003, (r.rotation - shift).norm() / .01});
      }
      // Keep the worst residual and a 1 mm image-fit floor coherent
      m_slopeError = (residual + V::Constant(.001)) / (-rows.front().dt);
    }
    // Finite-differencing outliers produces unphysical launches. Fall back
    // to the single visual position when the local fit is inconsistent.
    if (m_velocity.norm() > .25 || (m_anchor.p - last.base.p).norm() > .015)
    {
      m_anchor = last.base;
      m_velocity.setZero();
      m_slopeError = V::Constant(.30);
      m_visualFlags |= Ambiguous;
    }
    else
    {
      // Preserve the rapid panel response when the encoder is in motion
      const bool average = shift.norm() < .01 && std::abs(m_lidRate) < .04;
      if (average)
        m_anchor.r = last.base.r * Turn(shift);
      m_fitted = true;
      for (auto& k : m_knots)
        k.intercept = k.slope = k.attitude = 0;
      double relativeSlope = 0;
      for (auto& r : rows)
      {
        auto& knot = *r.knot;
        knot.slope = r.weight * (r.dt - mean) / variance;
        knot.intercept = r.weight / weight - mean * knot.slope;
        knot.attitude = average ? r.weight / weight : double(&knot == &last);
        // For a slope, any constant common survey column cancels.
        const double delta =
            SharedDelta(knot.fix, last.fix, knot.base, last.base, m_c.angleError).x();
        relativeSlope += std::abs(knot.slope) * (std::isfinite(delta) ? delta : .30);
      }
      m_slopeError.array() += relativeSlope;
    }
  }
  if (m_knots.size() < 8 || span < .5)
    return;
  V shared = V::Zero();
  double travel = 0, rotation = 0, opening = 0;
  for (const auto& k : m_knots)
  {
    shared = shared.cwiseMax(SharedDelta(first.fix, k.fix, first.base, k.base, m_c.angleError));
    travel = std::max(travel, (k.base.p - first.base.p).norm());
    rotation = std::max(rotation, Log(first.base.r.transpose() * k.base.r).norm());
    m_pixelRate = std::max(m_pixelRate, PixelTravel(first.fix, k.fix) / span);
    opening = std::max(opening, std::abs(k.step.angle - first.step.angle));
  }
  // Relative jitter floors stay common across this short window. These
  // are conditional drift screens, not absolute confidence intervals.
  m_speed = (travel + shared.x() + .002) / span;
  m_rate = (rotation + shared.y() + .002) / span;
  // Keep slow lift speeds well outside the possible-rest region.
  // An independent image veto covers coherent motion within the T0 noise.
  m_veto = 0;
  if (!std::isfinite(m_speed) || !std::isfinite(m_rate) || !std::isfinite(m_pixelRate))
    m_veto |= MissingReferences;
  if (m_speed > .012)
    m_veto |= HingeTravel;
  if (m_rate > .012)
    m_veto |= HingeTurn;
  if (m_pixelRate > 2.)
    m_veto |= ImageTravel;
  if (opening > .005)
    m_veto |= PanelChange;
  if (m_visualFlags & Ambiguous)
    m_veto |= Inconsistent;
  if (!m_veto)
    m_visualFlags |= QuietVision;
  if (opening > .01)
    m_visualFlags |= Articulating;
  if (Log(first.step.turn.transpose() * last.step.turn).norm() > .01)
    m_visualFlags |= Rotating;
  if ((first.base.p - last.base.p).norm() > .009 && m_pixelRate > 2. &&
      std::isfinite(m_pixelRate) && !(m_visualFlags & (Articulating | Rotating)))
  {
    m_visualFlags |= Translating;
    if ((m_velocity - (last.base.p - first.base.p) / span).norm() < .012 &&
        m_velocity.norm() > .012)
      m_visualFlags |= ConstantSpeed;
  }
}

std::optional<Solution> Window::Update(const Frame& sample, Stamp receipt)
{
  const auto t = sample.time;
  if (t <= 0 || receipt < t || receipt < m_receipt || receipt - t > imuLease ||
      sample.lidTime <= 0 || sample.lidTime > t || t - sample.lidTime > lidLease ||
      sample.lidTime < m_lastAngle || !std::isfinite(sample.opening) ||
      !(sample.opening + m_c.zero >= 0 && sample.opening + m_c.zero <= std::numbers::pi) ||
      (sample.lidTime == m_lastAngle && m_angle != sample.opening) || !sample.force.allFinite() ||
      !sample.gyro.allFinite() || (!m_steps.empty() && t <= m_steps.back().time))
  {
    Reset();
    return {};
  }
  if (!m_steps.empty() && t - m_steps.back().time > imuLease)
    Reset();
  m_receipt = receipt;
  if (!m_origin)
    m_origin = t;
  const auto supported = m_support.Update(sample);
  if (sample.lidTime != m_lastAngle)
  {
    m_rateValid = m_lastAngle && sample.lidTime - m_lastAngle <= lidLease;
    m_lidRate =
        m_rateValid ? (sample.opening - m_angle) / Seconds(sample.lidTime - m_lastAngle) : 0;
    m_angle = sample.opening;
    m_lastAngle = sample.lidTime;
  }
  const V force = m_c.mount * sample.force - m_ba;
  const V rate = m_c.mount * sample.gyro - m_bg;
  const double dt = m_steps.empty() ? 0. : Seconds(t - m_steps.back().time);
  Step now;
  now.time = t;
  now.angle = sample.opening + m_c.zero;
  if (!dt)
  {
    // Gravity direction is provisional until corroborated by quiet data
    if (force.norm() < gravity * .5)
    {
      Reset();
      return {};
    }
    m_gravity = force.normalized() * gravity;
    m_lastMotion = t;
  }
  const V angular = m_options.gyro ? rate : V::Zero();
  const R step = Turn((m_oldRate + angular) * (.5 * dt));
  m_gravity = step.transpose() * m_gravity;
  V linear = force - m_gravity;
  if (dt > 0)
  {
    // Move specific force to the hinge using the calibrated IMU lever
    linear -=
        ((angular - m_oldRate) / dt).cross(m_c.lever) + angular.cross(angular.cross(m_c.lever));
    const Step& old = m_steps.back();
    now.turn = old.turn * step;
    V acc = V::Zero();
    if (m_options.force)
      acc = now.turn * linear;
    now.speed = old.speed + dt * acc;
    now.position = old.position + dt * old.speed + .5 * dt * dt * acc;
  }
  m_oldRate = angular;
  m_steps.push_back(now);
  while (t - m_steps.front().time > lag || m_steps.size() > 1024)
    m_steps.pop_front();

  const auto sig = m_detector.Update(Seconds(t - m_origin), {rate.x(), rate.y(), rate.z()},
                                     {linear.x(), linear.y(), linear.z()});
  const auto& d = m_c.detector;
  const bool calm =
      rate.norm() <= d.gyro_enter_threshold_rads && linear.norm() <= d.accel_enter_threshold_mps2;
  if (!calm || std::abs(m_lidRate) > .08)
    m_lastMotion = t;
  // A low-bandwidth direction estimate suppresses slow tilt error. It
  // never updates bias or velocity unless both witnesses are present.
  if (force.norm() > 0 && std::abs(force.norm() - gravity) < d.accel_enter_threshold_mps2)
  {
    const double gain = -std::expm1(-dt / 2.);
    m_gravity = (m_gravity + gain * (force - m_gravity)).normalized() * gravity;
  }
  m_rateBody = rate;
  m_linear = linear;
  m_specific = force - m_gravity;
  m_quiet = sig && sig->stationary;
  if (!supported || m_knots.empty() || supported->visual != m_knots.back().base.time)
  {
    m_flags = Unsupported;
    if (m_quiet)
      m_flags |= QuietIMU;
    return {};
  }
  return Predict(dt);
}

std::optional<Solution> Window::Corrected()
{
  if (m_steps.empty() || m_knots.empty() || m_receipt != m_knots.back().fix.available)
    return {};
  return Predict(0.);
}

std::optional<Solution> Window::Predict(double learnSeconds)
{
  const auto& now = m_steps.back();
  const Stamp t = now.time;
  const auto& d = m_c.detector;
  const V& rate = m_rateBody;
  const V& linear = m_linear;
  m_flags = m_visualFlags;
  if (m_quiet)
    m_flags |= QuietIMU;
  if (std::abs(m_lidRate) > .08)
    m_flags |= Articulating;
  if (rate.norm() > .05)
    m_flags |= Rotating;
  if (m_receipt - m_knots.back().base.time > cameraLease || m_receipt - m_lastAngle > lidLease ||
      m_receipt - t > imuLease)
  {
    m_flags |= Unsupported;
    return {};
  }
  const auto& last = m_knots.back();
  uint32_t veto = m_veto;
  if (m_flags & (Rejected | Translating | Rotating | Articulating | Ambiguous))
    veto |= MotionEvidence;
  if (!(m_flags & QuietIMU))
    veto |= DetectorMoving;
  if (t < m_lastMotion || Seconds(t - m_lastMotion) < d.min_stationary_sec)
    veto |= Dwell;
  if (rate.norm() > d.gyro_enter_threshold_rads)
    veto |= GyroMotion;
  if (linear.norm() > d.accel_enter_threshold_mps2)
    veto |= ForceMotion;
  if (std::abs(now.angle - last.step.angle) > .005)
    veto |= PanelChange;
  const bool rest = veto == 0 && (m_flags & QuietVision);
  if (rest)
    m_flags |= Confirmed;
  if (!(m_flags & (Confirmed | Rotating | Translating | Articulating)))
    m_flags |= Ambiguous;
  Solution sol;
  sol.available = last.fix.available;
  sol.flags = m_flags;
  sol.relativeSpeed = m_speed;
  sol.relativeRate = m_rate;
  sol.pixelRate = m_pixelRate;
  auto& s = sol.pose;
  s.veto = veto;
  s.visual = last.base.time;
  s.lid = m_lastAngle;
  s.inertialQuiet = (m_flags & QuietIMU) != 0;
  s.rest = rest && m_options.corrections;
  s.opening = m_options.hinge ? now.angle : last.step.angle;
  s.rate = m_lidRate;
  s.rateValid = m_rateValid;
  s.linear = m_specific;
  s.omega = rate;
  if (s.rest && learnSeconds > 0)
  {
    // Learn only observable bias components over ten stationary dwells
    const double gain = -std::expm1(-learnSeconds / (10 * d.min_stationary_sec));
    m_bg += gain * rate;
    const V vertical = m_gravity / gravity;
    m_ba += gain * vertical.dot(linear) * vertical;
  }
  s.bg = m_bg;
  s.ba = m_ba;
  auto& b = s.base;
  b = m_anchor;
  const double age = Seconds(t - b.time);
  const R world = b.r * last.step.turn.transpose();
  // Rewind at the measured exposure. Replay only the subsequent impulses,
  // including any acceleration during delayed visual confirmation.
  V initial = m_velocity;
  if (s.rest)
    initial.setZero();
  b.time = t;
  b.p += age * initial + world * (now.position - last.step.position - age * last.step.speed);
  b.r = world * now.turn;
  s.velocity = initial + world * (now.speed - last.step.speed);
  sol.acceleration = b.r * linear;
  s.panel = b.r * Hinge(s.opening);
  s.optical.p = b.p + s.panel * m_c.lens;
  s.optical.r = s.panel * m_c.optical;
  s.optical.time = t;
  // Carry a conditional envelope, never divide a common survey or scale
  // error by frame count. Keep shared timing effects coherent over age.
  const double rotation = m_c.gyroError * age + rate.norm() * m_c.syncError;
  const double acceleration = m_c.accelError + gravity * (rotation + m_c.angleError);
  sol.velocityError = m_slopeError + V::Constant(acceleration * (age + m_c.syncError));
  if (m_fitted)
  {
    // Propagate the actual joint influence of each knot on position
    // and attitude. Weighted Cauchy permits arbitrary cross-frame
    // correlation, including shared map and optical errors.
    Cov envelope = Cov::Zero();
    double sum = 0;
    for (const auto& k : m_knots)
    {
      const double position = k.intercept + (s.rest ? 0 : age * k.slope);
      const double w = std::max(std::abs(position), k.attitude);
      if (w <= 0)
        continue;
      Cov j = Cov::Identity();
      j.diagonal().head<3>() *= position;
      j.diagonal().tail<3>() *= k.attitude;
      envelope += j * k.base.cov * j.transpose() / w;
      sum += w;
    }
    b.cov = sum * envelope;
    const V shift = m_anchor.p - last.base.p;
    b.cov.topLeftCorner<3, 3>() += shift * shift.transpose();
  }
  const V travel = sol.velocityError * age + s.velocity.cwiseAbs() * m_c.syncError;
  b.cov.diagonal().head<3>() += travel.array().square().matrix();
  b.cov.diagonal().tail<3>().array() += rotation * rotation;
  s.optical.cov = Transport(b.cov, s.optical.p - b.p);
  const double tilt = m_c.angleError + std::abs(m_lidRate) * (m_c.syncError + Seconds(t - s.lid));
  s.optical.cov.diagonal().tail<3>().array() += tilt * tilt;
  s.optical.cov.diagonal().head<3>().array() += m_c.lens.squaredNorm() * tilt * tilt;
  return sol;
}
} // namespace OASIS::Laptop
