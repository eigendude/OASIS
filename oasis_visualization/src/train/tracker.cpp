/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "tracker.hpp"

#include "scene.hpp"

#include <algorithm>
#include <bit>
#include <cmath>

namespace OASIS::TRAIN
{
namespace
{
// Upper time bound on open-loop display and retained correction history
constexpr double COAST = 2.0;
constexpr double HISTORY = 8.0;
constexpr double MAX_SIGMA = .18; // metres, just over one car wheelbase
constexpr double INPUT_AGE = .45;

void Advance(State& s, double dt, const Drive* drive, TrackerTrace* trace)
{
  // A weak drive prior, never a wheel odometer. Only measured voltage
  // consistent with a fresh signed command can accelerate the prior.
  const bool valid = drive && s.time - drive->time < INPUT_AGE;
  if (trace)
  {
    const auto index = trace->count++;
    if (index < trace->steps.size())
      trace->steps[index] = {s.time, dt, valid ? std::optional(*drive) : std::nullopt};
  }
  const bool parked = valid && std::abs(drive->duty) < .004 && std::abs(drive->volts) < .4;
  const bool powered = valid && !parked && drive->supply > 1 && drive->volts * drive->duty > 0;
  double acceleration = 0;
  double noise = .65; // m/s^2 RMS for unknown drive
  double damping = 0;
  if (parked)
  {
    // Slow to rest over a few exposures. Do not lock a manually moved car.
    damping = 2.0;
    noise = std::abs(s.mean[1]) < .035 ? .045 : .45;
  }
  else if (powered)
  {
    const double fraction = std::min(std::abs(drive->duty), std::abs(drive->volts) / drive->supply);
    // A substantial load with little observed motion could mean slip
    // or a stall. Weaken the command and increase process variance.
    const double load =
        drive->meters
            ? std::clamp(std::max(std::abs(drive->amps) / .8, std::abs(drive->watts) / 8.), 0., 1.)
            : .5;
    const double slip = std::abs(s.mean[1]) < .05 ? load : load * .3;
    acceleration = std::copysign(.65 * fraction * (1 - slip), drive->duty);
    noise = .7 + 1.1 * slip + .4 * fraction;
    damping = .2;
  }
  // Linear acceleration over steps <=50 ms, with random acceleration
  // and a small independent position diffusion for unmodelled disturbances
  const cv::Matx22d f(1, dt - .5 * damping * dt * dt, 0, 1 - damping * dt);
  const cv::Vec2d g(.5 * dt * dt, dt);
  s.mean = f * s.mean + g * acceleration;
  const double q = noise * noise * .05;
  const cv::Matx22d process(q * dt * dt * dt / 3 + dt * 1e-6, q * dt * dt / 2, q * dt * dt / 2,
                            q * dt);
  s.cov = f * s.cov * f.t() + process;
  s.time += dt;
}

TrackerTrace::Innovation Update(State& s, int axis, double innovation, double variance)
{
  cv::Vec2d gain(s.cov(0, axis), s.cov(1, axis));
  const double total = s.cov(axis, axis) + variance;
  gain *= 1. / total;
  s.mean += gain * innovation;
  cv::Matx22d a = cv::Matx22d::eye();
  a(0, axis) -= gain[0];
  a(1, axis) -= gain[1];
  // Joseph form preserves positive semidefiniteness at low visual variance
  s.cov = a * s.cov * a.t() + (gain * gain.t()) * variance;
  return {innovation, total, gain};
}
} // namespace

void Tracker::Input(const Drive& d)
{
  if (!std::isfinite(d.time) || !std::isfinite(d.duty) || std::abs(d.duty) > 1 ||
      !std::isfinite(d.supply) || !std::isfinite(d.volts) || !std::isfinite(d.amps) ||
      !std::isfinite(d.watts) || (!m_inputs.empty() && d.time <= m_inputs.back().time))
    return;
  m_inputs.push_back(d);
  while (m_inputs.size() > 1 && m_inputs.front().time < d.time - HISTORY - COAST)
    m_inputs.pop_front();
}

State Tracker::Propagate(State s, double t, TrackerTrace* trace) const
{
  auto next = std::upper_bound(m_inputs.begin(), m_inputs.end(), s.time,
                               [](double time, const Drive& d) { return time < d.time; });
  while (s.time < t)
  {
    const Drive* input = next == m_inputs.begin() ? nullptr : &*std::prev(next);
    const double end = next == m_inputs.end() ? t : std::min(t, next->time);
    while (s.time < end)
    {
      const double dt = std::min(.05, end - s.time);
      Advance(s, dt, input, trace);
    }
    if (next != m_inputs.end())
      ++next;
  }
  return s;
}

bool Tracker::Correct(const State& obs, TrackerTrace* trace)
{
  // Station searches two 128 mm straights either side of J1, one
  // straight from J0. Its close view crosses the loop seam.
  constexpr double straight = .128;
  constexpr unsigned station = 1, hallway = 2, falcon = 4;
  const bool direct =
      obs.views == station && std::abs(Delta(obs.mean[0], straight, m_length)) <= 2 * straight;
  const bool multiple = obs.views <= (station | hallway | falcon) && std::popcount(obs.views) >= 2;
  if ((!direct && !multiple) || !std::isfinite(obs.time) || !std::isfinite(obs.mean[0]) ||
      !std::isfinite(obs.cov(0, 0)) || obs.cov(0, 0) <= 0 ||
      obs.cov(0, 0) > MAX_SIGMA * MAX_SIGMA ||
      (!m_history.empty() && obs.time <= m_history.back().time))
  {
    if (trace)
    {
      *trace = TrackerTrace{trace->steps};
      trace->event = TrackerTrace::Event::REJECTED;
      trace->measurement = obs;
      if (!m_history.empty())
        trace->last = m_history.back();
    }
    return false;
  }
  State s = obs;
  const bool speed = obs.cov(1, 1) > 0 && std::isfinite(obs.cov(1, 1)) && std::abs(obs.mean[1]) < 4;
  s.mean[1] = speed ? obs.mean[1] : 0.;
  s.cov = cv::Matx22d(std::max(1e-6, obs.cov(0, 0)), 0., 0.,
                      speed ? std::max(.0025, obs.cov(1, 1)) : .16);
  const auto estimate = At(obs.time, trace);
  if (trace)
  {
    trace->event = TrackerTrace::Event::INITIALIZED;
    trace->measurement = obs;
  }
  if (estimate)
  {
    State prior = *estimate;
    const double residual = Delta(obs.mean[0], prior.mean[0], m_length);
    const double variance = prior.cov(0, 0) + s.cov(0, 0);
    const double sigma = std::sqrt(variance);
    if (trace)
      trace->gate = TrackerTrace::Innovation{residual, variance, {}};
    // Two nearby confirmations reacquire a relocated car, even if it was
    // hand-carried, without accepting a single remote outlier.
    if (std::abs(residual) > std::max(.065, 4 * sigma))
    {
      if (!m_candidate || obs.time - m_candidate->time > .4 ||
          std::abs(Delta(obs.mean[0], m_candidate->mean[0], m_length)) > .18)
      {
        m_candidate = obs;
        if (trace)
          trace->event = TrackerTrace::Event::CANDIDATE;
        return false;
      }
      if (trace)
        trace->event = TrackerTrace::Event::REACQUIRED;
    }
    else
    {
      // Increase mobility on unexpected displacement or flow, even at zero PWM
      if (std::abs(residual) > 3 * sigma || (speed && std::abs(obs.mean[1] - prior.mean[1]) > .12))
      {
        prior.cov(0, 0) += residual * residual;
        prior.cov(1, 1) += .09;
      }
      const auto position = Update(prior, 0, residual, s.cov(0, 0));
      if (trace)
      {
        trace->event = TrackerTrace::Event::CORRECTED;
        trace->position = position;
      }
      // LK velocity and position use the same images. Inflate its variance
      // and reject extreme disagreement before the sequential update.
      if (speed && std::abs(obs.mean[1] - prior.mean[1]) < .85)
      {
        const auto velocity = Update(prior, 1, obs.mean[1] - prior.mean[1], 2 * s.cov(1, 1));
        if (trace)
          trace->velocity = velocity;
      }
      s.mean = prior.mean;
      s.cov = prior.cov;
    }
  }
  if (trace)
    trace->posterior = s;
  m_candidate.reset();
  m_history.push_back(s);
  while (m_history.size() > 1 && m_history.front().time < s.time - HISTORY)
    m_history.pop_front();
  return true;
}

std::optional<State> Tracker::At(double t, TrackerTrace* trace) const
{
  if (trace)
    *trace = TrackerTrace{trace->steps};
  if (!std::isfinite(t) || m_history.empty() || t < m_history.back().time - HISTORY)
    return {};
  const auto it = std::upper_bound(m_history.begin(), m_history.end(), t,
                                   [](double time, const State& s) { return time < s.time; });
  if (it == m_history.begin())
    return {};
  const State& last = *std::prev(it);
  if (trace)
    trace->last = last;
  if (t - last.time > COAST)
    return {};
  State estimate = Propagate(last, t, trace);
  if (estimate.cov(0, 0) > MAX_SIGMA * MAX_SIGMA)
    return {};
  if (trace)
  {
    trace->event = TrackerTrace::Event::PREDICTED;
    trace->prior = estimate;
  }
  return estimate;
}
} // namespace OASIS::TRAIN
