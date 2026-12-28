/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "orbit_playback.hpp"

#include <algorithm>
#include <cmath>

namespace OASIS::TRAIN
{
namespace
{
using namespace std::chrono_literals;

// Half the 160 mm surveyed axle chord. The mesh spans -1.6 to 148.2 mm
// vertically. Frame its middle instead of looking at the rear rail contact.
constexpr double MIDPOINT = .080;
constexpr double BODY_HEIGHT = .073;

// The two extremities of the installed 78-piece survey, in forward order
constexpr int FAR_APEX = 34;
constexpr int NEAR_APEX = 74;

// Start letting the train lead three quarters of a lap after pickup
constexpr double RELEASE = .75;

double Ease(double x)
{
  x = std::clamp(x, 0., 1.);
  return x * x * (3. - 2. * x);
}

// Map the extended shot back to one revolution. Blend rates over an
// eighth of a lap centered on release so the eye never has to catch up.
double TurnProgress(double laps, double finish)
{
  constexpr double width = 1. / 8.;
  constexpr double start = RELEASE - width / 2;
  const double rate = (1. - RELEASE) / (finish - RELEASE);
  if (laps <= start)
    return laps;
  if (laps >= start + width)
    return 1. - rate * (finish - laps);

  // Integral of Ease from 0 to u. Its area at 1 is half the blend width
  // in lap units, joining the two linear sections at matching speeds.
  const double u = (laps - start) / width;
  return laps - (1. - rate) * width * u * u * u * (1. - .5 * u);
}

template<class Rep, class Period>
double Seconds(std::chrono::duration<Rep, Period> d)
{
  return std::chrono::duration<double>(d).count();
}
} // namespace

void OrbitPlayback::SetHudOpen(bool open)
{
  if (open == m_open)
    return;
  if (!open)
    *this = {};
  m_open = open;
  m_resume = Time::min();
}

void OrbitPlayback::Live(Time now)
{
  const bool open = m_open;
  *this = {};
  m_open = open;
  // Use the same live pause as the end of a turn
  m_resume = now + 3s;
}

void OrbitPlayback::Start(Time now)
{
  m_manual = true;
  m_start = now;
}

std::optional<double> OrbitPlayback::Update(Time now, bool registered)
{
  if (m_start)
  {
    const double seconds = Seconds(now - *m_start);
    if (seconds < DURATION)
      return seconds;
    m_manual = false;
    m_start.reset();
    m_resume = now + 3s;
  }
  if (m_open && registered && now >= m_resume)
  {
    m_start = now;
    return 0.;
  }
  return {};
}

bool OrbitPlayback::Advance(const Scene& scene, Stamp exposure, std::optional<OrbitSample> sample)
{
  // Never refresh a prediction by its query time. The estimate is already
  // at exposure, so its observation age must not be added to the position.
  // Reject impossible display rates above one half-loop per second
  const double length = scene.Length();
  const bool fresh = sample && sample->observed <= exposure &&
                     exposure - sample->observed <= 250ms && std::isfinite(sample->rear) &&
                     std::abs(sample->speed) < length / 2.;
  if (!m_progress)
  {
    // A slow departure can have the same speed as parked jitter. Confirm
    // it by displacement on a different observation before taking over.
    if (!fresh || sample->speed <= 0.)
      return false;
    const double station = scene.Distance(1);
    const double s = station + Delta(sample->rear, station, length);
    const double far = scene.Distance(FAR_APEX) - MIDPOINT;
    // Allow two straight pieces for the first velocity fix after departure
    const double next = s > scene.Distance(3) ? far + length : far;
    m_progress = Progress{exposure, sample->observed, s, sample->speed, s, next};
    return false;
  }

  auto& p = *m_progress;
  // Hold the same phase on duplicates and minor delivery reordering
  if (exposure <= p.frame && p.frame - exposure <= 250ms)
    return p.moving;
  // Do not join separate clock epochs or continue blind for a whole turn
  if (exposure < p.frame || exposure - p.support > 1s)
  {
    m_progress.reset();
    return false;
  }

  const double dt = Seconds(exposure - p.frame);
  p.frame = exposure;
  const double prediction = p.rear + p.speed * dt;
  p.rear = prediction;
  if (fresh && sample->observed > p.support)
  {
    const double error = Delta(sample->rear, prediction, length);
    // Reject a remote scenery match. Allow up to two pieces of residual
    // travel plus half a metre per second of drift through an occlusion.
    if (std::abs(error) <= scene.Distance(2) + .5 * Seconds(exposure - p.support))
    {
      p.support = sample->observed;
      // Correct phase by steering speed, never by teleporting the eye.
      // Spread small errors over 250 ms. Limit correction to 300 mm/s
      // and smooth velocity over two 15 Hz frames, also on reacquisition.
      const double desired = sample->speed + std::clamp(error / .25, -.30, .30);
      const double gain = -std::expm1(-dt / (2. / 15.));
      // Bound visual acceleration to one m/s of change in half a second
      const double dv = std::clamp(gain * (desired - p.speed), -2. * dt, 2. * dt);
      const double v = std::max(0., p.speed + dv);
      p.rear += .5 * (v - p.speed) * dt;
      p.speed = v;
      // Require at least half an axle chord of observed displacement,
      // so a single nonzero velocity never takes over the idle orbit.
      if (!p.moving && sample->speed > 0. && prediction + error - p.origin >= MIDPOINT)
      {
        p.moving = true;
        p.origin = p.rear;
      }
      // Let the eye brake to within 50 mm/s of rest before releasing.
      // A small positive forward speed can still carry a slow passage.
      if (sample->speed <= 0. && p.speed < .05)
      {
        m_progress.reset();
        return false;
      }
    }
  }
  return p.moving;
}

std::optional<double> OrbitPlayback::Update(Time now,
                                            bool registered,
                                            const Scene& scene,
                                            Stamp exposure,
                                            std::optional<OrbitSample> sample,
                                            bool followBoxcar)
{
  if (!followBoxcar)
  {
    // Drop any tracking turn or return immediately. Keep the steady-clock
    // turn and its live pause intact, including a manually requested turn.
    m_progress.reset();
    m_shot.reset();
    m_focus.reset();
    m_return.reset();
    return Update(now, registered);
  }
  if (!m_open || m_manual)
    return Update(now, registered);

  const bool wasMoving = m_progress && m_progress->moving;
  // A single frame interval can span the entire entrance window
  const bool approaching =
      wasMoving && m_progress->rear < m_progress->next && exposure - m_progress->frame <= 250ms;
  const bool moving = Advance(scene, exposure, sample);
  if (wasMoving && !moving)
    m_resume = now + 3s;
  // Defer a new idle orbit for an apparent departure above 100 mm/s.
  // Below that, allow idle playback until actual displacement confirms it.
  if (!m_start && !m_return && !m_shot && m_progress && !moving && m_progress->speed >= .10)
    return {};
  if (!m_return && ((moving && m_start) || (!moving && m_shot)))
  {
    // Interrupt an idle flyby on departure or fade a lost lock
    m_from = m_shot ? *m_shot : std::min(DURATION, Seconds(now - *m_start));
    m_gain = m_focus ? m_focus->weight : 0.;
    m_homeProgress = 0.;
    m_start.reset();
    m_shot.reset();
    m_return = now;
  }
  if (m_return)
  {
    const double elapsed = Seconds(now - *m_return);
    if (m_focus)
    {
      // On loss finish forward at idle speed. Dissolve the framing
      // over one second or the remaining lens ramp, whichever is shorter.
      const double left = DURATION - m_from;
      if (elapsed < left)
      {
        m_focus->weight = m_gain * (1. - Ease(elapsed / std::min(1., left)));
        return m_from + elapsed;
      }
    }
    else
    {
      // On departure take the shorter way home, allowing up to four
      // seconds for a half turn and 500 ms for a short return.
      const double end = m_from < DURATION / 2 ? 0. : DURATION;
      const double duration = std::max(.5, std::abs(end - m_from) / 2.);
      // A fast departure can reach J34 before that timer expires. Finish
      // two straight pieces early, keeping the progress already made if
      // the train slows or drops out on the way home.
      m_homeProgress = std::max(m_homeProgress, elapsed / duration);
      if (moving)
      {
        const auto& p = *m_progress;
        const double approach = p.next - scene.Distance(2) - p.origin;
        if (approach > 0.)
          m_homeProgress = std::max(m_homeProgress, (p.rear - p.origin) / approach);
      }
      if (m_homeProgress < 1.)
        return std::lerp(m_from, end, Ease(m_homeProgress));
    }
    m_return.reset();
    m_focus.reset();
    m_resume = now + 3s;
  }
  if (!moving)
    return Update(now, registered);

  auto& p = *m_progress;
  const double distance = p.rear - p.next;
  if (distance < 0)
    return {};
  if (!m_shot)
  {
    // Require registration at launch. Short car outages can coast through
    // the apex. Skip a missed entrance instead of jumping into mid-shot.
    if (distance > MIDPOINT && !(approaching && registered))
    {
      p.next += scene.Length();
      return {};
    }
    if (!registered)
      return {};
  }
  const double near = scene.Distance(NEAR_APEX);
  const double mid = (near - scene.Distance(FAR_APEX)) / scene.Length();
  const double laps = distance / scene.Length();
  // Land on the return straight about five pieces before the Station apex
  const double finish = 1. + mid - 1. / 16.;
  if (laps >= finish)
  {
    m_focus.reset();
    m_shot.reset();
    // Keep every other J34 as the pickup, independent of the longer finish
    p.next += 2. * scene.Length();
    return {};
  }

  // Map the Station apex exactly to the midpoint, without a rate change
  // there. The two routes between apexes differ slightly in length.
  const double x = TurnProgress(laps, finish);
  const double phase = x + (.5 - mid) * x * (1. - x) / (mid * (1. - mid));
  m_shot = phase * DURATION;
  // Acquire with the 1.5 s lens ramp. Release the gaze over the last
  // straight and far curve, ending an eighth of a lap past J34.
  const double lock = Ease(*m_shot / 1.5) * (1. - Ease((laps - RELEASE) / (1.125 - RELEASE)));
  const cv::Vec3d center(MIDPOINT, 0., BODY_HEIGHT);
  m_focus = OrbitFocus{scene.Pose(p.rear) * center, scene.Pose(near - MIDPOINT) * center, lock};
  return m_shot;
}
} // namespace OASIS::TRAIN
