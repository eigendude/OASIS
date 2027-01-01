/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "imu/spu/Decode.hpp"
#include "localization/Laptop.hpp"
#include "localization/LaptopWindow.hpp"

#include <numbers>

#include <gtest/gtest.h>

namespace
{
using namespace OASIS::Laptop;
using namespace OASIS::SPU;
constexpr auto pi = std::numbers::pi;
// Synthetic stimuli and thresholds. Never an installation calibration.
Calibration Fixture()
{
  Calibration c;
  c.angleError = .0001;
  c.accelError = .03;
  c.gyroError = .001;
  c.syncError = .001;
  c.restSpeed = .01;
  c.restRate = .01;
  c.detector = {.01, .02, .06, .12, .2, .02, .003, .003, 1e6, 1e6};
  return c;
}
const R level = Eigen::AngleAxisd(pi / 2, V::UnitX()).toRotationMatrix();
const Stamp origin = 1798770000000000000;
constexpr Stamp period = 10000000;
Frame At(int i, double a = 1.8)
{
  Frame f;
  f.time = f.lidTime = origin + i * period;
  f.force = V(0, 9.80665, 0);
  f.opening = a;
  return f;
}
Pose Camera(const Frame& f, const V& hinge = V::Zero(), const R& base = level)
{
  const R panel = base * Eigen::AngleAxisd(pi / 2 - f.opening, V::UnitX()).toRotationMatrix();
  Pose p;
  p.time = f.time;
  p.r = panel * Fixture().optical;
  p.p = hinge + panel * Fixture().lens;
  p.cov = Cov::Identity() * 1e-10;
  return p;
}
TEST(Spu, BufferedReportsPreserveAllSourcePairs)
{
  Pairing pairing;
  Report sample;
  sample.valid = true;
  sample.event = "input";
  sample.data.resize(22);
  for (int i = 0; i < 8; ++i)
  {
    sample.product = "accel";
    sample.stamp = origin + 1250000 * i;
    sample.data[6] = i;
    EXPECT_FALSE(pairing.Add(sample));
  }
  for (int i = 0; i < 8; ++i)
  {
    sample.product = "gyro";
    sample.stamp = origin + 1250000 * i + 500;
    sample.data[6] = 10 + i;
    auto p = pairing.Add(sample);
    ASSERT_TRUE(p);
    EXPECT_EQ(p->a[0], i);
    EXPECT_EQ(p->w[0], 10 + i);
    EXPECT_EQ(p->gyro - p->accel, 500);
  }
  EXPECT_EQ(pairing.Missed(), 0u);
  EXPECT_FALSE(pairing.Add(sample));
  EXPECT_EQ(pairing.Missed(), 1u);
  pairing.Clear();
  sample.product = "accel";
  for (int i = 0; i < 40; ++i)
  {
    sample.stamp = origin + i * 1250000;
    EXPECT_FALSE(pairing.Add(sample));
  }
  EXPECT_EQ(pairing.Missed(), 9u);
  sample.product = "gyro";
  sample.stamp = origin + 10 * 1250000;
  ASSERT_TRUE(pairing.Add(sample));
  EXPECT_EQ(pairing.Missed(), 11u);
}

TEST(Spu, HalfPeriodPhasePreservesOrderThroughJitter)
{
  Pairing pairing;
  Report sample;
  sample.valid = true;
  sample.event = "input";
  sample.data.resize(22);
  for (int i = 0; i < 8; i++)
  {
    sample.product = "accel";
    sample.stamp = origin + 2500000 * i;
    ASSERT_FALSE(pairing.Add(sample));
  }
  for (int i = 0; i < 8; i++)
  {
    sample.product = "gyro";
    sample.stamp = origin + 2500000 * i + 1250000 + (i % 2 ? -500 : 500);
    const auto pair = pairing.Add(sample);
    ASSERT_TRUE(pair);
    EXPECT_EQ(pair->accel, origin + 2500000 * i);
    EXPECT_EQ(pair->gyro, sample.stamp);
  }
  EXPECT_EQ(pairing.Missed(), 0u);
}

TEST(Spu, WireBoundariesAndOneUsePairs)
{
  Report r;
  r.product = "accel";
  r.event = "input";
  r.valid = true;
  r.stamp = origin;
  r.data.resize(22);
  r.data[9] = 128;
  r.data[10] = 1;
  r.data[14] = r.data[15] = r.data[16] = r.data[17] = 255;
  auto words = MotionWords(r.data);
  ASSERT_TRUE(words);
  EXPECT_EQ((*words)[0], INT32_MIN);
  EXPECT_EQ((*words)[1], 1);
  EXPECT_EQ((*words)[2], -1);
  Pairing pairs;
  EXPECT_FALSE(pairs.Add(r));
  r.product = "gyro";
  r.stamp += 5000000;
  EXPECT_FALSE(pairs.Add(r));
  EXPECT_EQ(pairs.Missed(), 1u);
  r.product = "accel";
  EXPECT_TRUE(pairs.Add(r));
  EXPECT_FALSE(pairs.Add(r));
  r.data.pop_back();
  EXPECT_FALSE(MotionWords(r.data));
  EXPECT_FALSE(pairs.Add(r));
  EXPECT_EQ(pairs.Missed(), 3u);
  r.product = "las";
  r.id = 1;
  r.data = {1, 90, 0};
  ASSERT_TRUE(Opening(r));
  EXPECT_DOUBLE_EQ(*Opening(r), pi / 2);
  r.data[2] = 1;
  EXPECT_FALSE(Opening(r));
  r.data = {1, 90, 0};
  r.status = 1;
  EXPECT_FALSE(Opening(r));
}
TEST(Laptop, FineLidRejectsStaleLayouts)
{
  Report r;
  r.product = "las";
  r.event = "poll";
  r.id = 7;
  r.data = {7, 0x27, 0x23, 0, 0};
  ASSERT_TRUE(FineOpening(r));
  EXPECT_NEAR(*FineOpening(r), 89.99 * pi / 180, 1e-12);
  r.data.back() = 1;
  EXPECT_FALSE(FineOpening(r));
  r.data.back() = 0;
  r.data.front() = 1;
  EXPECT_FALSE(FineOpening(r));
  r.data.front() = 7;
  r.status = 1;
  EXPECT_FALSE(FineOpening(r));
  r.status = 0;
  r.data.pop_back();
  EXPECT_FALSE(FineOpening(r));
}

TEST(Laptop, LidOnlyWithDelayedVisionAndTyping)
{
  Tracker tracker(Fixture());
  std::optional<State> s;
  for (int i = 0; i <= 100; i++)
  {
    auto f = At(i, 1. + .01 * i);
    s = tracker.Update(f);
    if (i >= 5 && i % 5 == 0)
      ASSERT_TRUE(tracker.Observe(Camera(At(i - 5, 1. + .01 * (i - 5)))));
    if (i > 10)
    {
      ASSERT_TRUE(s);
      EXPECT_LT(s->base.p.norm(), 1e-10);
      EXPECT_LT((s->optical.p - Camera(f).p).norm(), 1e-10);
      EXPECT_NEAR(s->rate, 1., 1e-10);
      EXPECT_LT((s->base.r - level).norm(), 1e-10);
    }
  }
  ASSERT_TRUE(s && s->rest);
  for (int i = 101; i <= 102; ++i)
  {
    auto f = At(i, 2.);
    f.force.x() = .3;
    s = tracker.Update(f);
    ASSERT_TRUE(s);
    EXPECT_EQ(s->rest, i == 101);
  }
}
TEST(Laptop, ReplayCanSeparateQuietEvidenceFromVelocityCorrections)
{
  Tracker tracker(Fixture(), false);
  std::optional<State> s;
  for (int i = 0; i <= 100; i++)
  {
    s = tracker.Update(At(i, 1.));
    if (i >= 5 && i % 5 == 0)
      ASSERT_TRUE(tracker.Observe(Camera(At(i - 5, 1.))));
  }
  ASSERT_TRUE(s && s->inertialQuiet);
  EXPECT_FALSE(s->rest);
  EXPECT_TRUE(s->ba.isZero() && s->bg.isZero());
}
TEST(Laptop, ConstantSpeedDeskVetoAndLapse)
{
  Tracker tracker(Fixture());
  std::optional<State> s;
  for (int i = 0; i <= 100; ++i)
  {
    auto f = At(i);
    s = tracker.Update(f);
    if (i % 5 == 0)
      ASSERT_TRUE(tracker.Observe(Camera(f, V(0, 0, .0005 * i))));
    if (s)
      EXPECT_FALSE(s->rest);
  }
  ASSERT_TRUE(s);
  EXPECT_NEAR(s->velocity.z(), .05, 1e-8);
  EXPECT_NEAR(s->base.p.z(), .05, 1e-8);
  double trace = 0;
  for (int i = 101; i <= 120; i++)
  {
    s = tracker.Update(At(i));
    ASSERT_TRUE(s);
    EXPECT_GT(s->base.cov.trace(), trace);
    trace = s->base.cov.trace();
  }
  EXPECT_FALSE(tracker.Update(At(121)));
  EXPECT_TRUE(tracker.Observe(Camera(At(121))));
  EXPECT_TRUE(tracker.Update(At(122)));
  EXPECT_FALSE(tracker.Update(At(200)));
}
TEST(Laptop, InputsAreNotReusableAcrossSleepOrConflictingGenerations)
{
  Tracker tracker(Fixture());
  tracker.Update(At(1));
  EXPECT_TRUE(tracker.Observe(Camera(At(1))));
  EXPECT_FALSE(tracker.Observe(Camera(At(1))));
  EXPECT_FALSE(tracker.Update(At(1)));
  EXPECT_FALSE(tracker.Update(At(2)));
  EXPECT_FALSE(tracker.Observe(Camera(At(1))));
  EXPECT_TRUE(tracker.Observe(Camera(At(2))));
  auto bad = At(3);
  bad.force.x() = NAN;
  EXPECT_FALSE(tracker.Update(bad));
  EXPECT_FALSE(tracker.Update(At(4)));
  EXPECT_TRUE(tracker.Observe(Camera(At(4))));
  tracker.Update(At(5));
  auto corrupt = Camera(At(5));
  corrupt.cov(0, 0) = -1;
  EXPECT_FALSE(tracker.Observe(corrupt));
  EXPECT_FALSE(tracker.Update(At(6)));
  auto stale = At(7);
  stale.lidTime -= 110000000;
  EXPECT_FALSE(tracker.Update(stale));
  EXPECT_THROW(Tracker(Calibration{}), std::invalid_argument);
}
TEST(Laptop, FirstDisplacedFixVetoesLongQuietHistory)
{
  Tracker tracker(Fixture());
  std::optional<State> s;
  for (int i = 0; i <= 55; i++)
  {
    s = tracker.Update(At(i));
    if (i < 55 && i % 5 == 0)
      ASSERT_TRUE(tracker.Observe(Camera(At(i))));
  }
  ASSERT_TRUE(s && s->rest);
  ASSERT_TRUE(tracker.Observe(Camera(At(55), V(0, 0, .002))));
  s = tracker.Update(At(56));
  ASSERT_TRUE(s);
  EXPECT_FALSE(s->rest);
  EXPECT_FALSE(tracker.Observe(Camera(At(55))));
  EXPECT_FALSE(tracker.Update(At(57)));
}

TEST(Laptop, FixedLidRotationWithOffsetSensor)
{
  auto c = Fixture();
  c.lever = V(.1, 0, .12);
  Tracker tracker(c);
  for (int i = 0; i <= 15; i++)
  {
    auto f = At(i);
    f.gyro = V(0, 1, 0);
    f.force += f.gyro.cross(f.gyro.cross(c.lever));
    auto s = tracker.Update(f);
    if (!i)
      ASSERT_TRUE(tracker.Observe(Camera(f)));
    else
    {
      ASSERT_TRUE(s);
      EXPECT_LT(s->base.p.norm(), 1e-10);
      EXPECT_NEAR(Eigen::AngleAxisd(s->base.r * level.transpose()).angle(), .01 * i, 1e-10);
      EXPECT_FALSE(s->rest);
    }
  }
}

Observation Image(const Frame& f, const V& p = V::Zero(), double px = 0)
{
  Observation o;
  o.camera = Camera(f, p);
  o.available = f.time + 160000000;
  o.epoch = 1;
  for (int i = 0; i < 12; ++i)
    o.pixels[i] = {px + i, 12};
  o.shared.push_back(Eigen::Matrix<double, 6, 1>::Zero());
  o.shared.front().x() = .02;
  o.camera.cov(0, 0) += .0004;
  return o;
}

Calibration QuietCalibration()
{
  auto c = Fixture();
  c.angleError = .02;
  c.restRate = c.restSpeed = .04;
  return c;
}

TEST(LaptopWindow, SharedZeroAndIndependentAgeVeto)
{
  Tracker original(QuietCalibration());
  Window candidate(QuietCalibration(), {.corrections = true});
  for (int i = 0; i < 130; ++i)
  {
    // Keep visual delivery just within the previous lease for this test.
    if (i >= 16 && i % 4 == 0)
    {
      const auto o = Image(At(i - 16));
      ASSERT_TRUE(original.Observe(o.camera));
      ASSERT_TRUE(candidate.Observe(o));
    }
    const auto f = At(i);
    auto a = original.Update(f);
    auto b = candidate.Update(f, f.time + 1000000);
    if (i < 90)
      continue;
    ASSERT_TRUE(a && b);
    EXPECT_TRUE(a->inertialQuiet);
    EXPECT_FALSE(a->rest);
    constexpr uint32_t veto =
        PairTravel | PairTurn | HistoryTravel | HistoryTurn | OldExposure | NoWitness;
    EXPECT_EQ(a->veto, veto);
    EXPECT_TRUE(b->pose.rest);
    EXPECT_EQ(b->pose.veto, 0u);
    EXPECT_NEAR(b->pose.velocity.norm(), 0, 1e-9);
    EXPECT_GE(b->pose.base.cov(0, 0), .0004 - 1e-12);
    EXPECT_LT(b->relativeRate, .005);
  }
}

TEST(LaptopWindow, SlowLiftAndAmbiguousEvidenceCannotTeachBias)
{
  for (int mode = 0; mode < 6; ++mode)
  {
    Window candidate(QuietCalibration(), {.corrections = true});
    int seen = 0;
    for (int i = 0; i < 130; ++i)
    {
      if (i >= 16 && (i - 16) % 5 == 0)
      {
        const double t = (i - 16) * .01;
        auto o = Image(At(i - 16), V(0, 0, mode == 0 ? .03 * t : 0), mode <= 1 ? 16 * t : 0);
        if (mode == 2)
          o.shared.clear();
        if (mode == 3)
          o.pixels.erase(0);
        if (mode == 4)
          o.shared[0].x() += .03 * t;
        if (mode == 5)
          o = Image(At(i - 16, 1.8 + t * .15));
        ASSERT_TRUE(candidate.Observe(o));
      }
      auto f = At(i, 1.8 + (mode == 5 ? .0015 * i : 0));
      auto s = candidate.Update(f, f.time + 1000000);
      if (i < 90 || !s)
        continue;
      ++seen;
      EXPECT_TRUE(s->flags & QuietIMU);
      EXPECT_FALSE(s->pose.rest);
      EXPECT_TRUE(s->pose.ba.isZero() && s->pose.bg.isZero());
      if (mode == 0)
      {
        EXPECT_TRUE(s->flags & ConstantSpeed);
        EXPECT_TRUE(s->flags & Translating);
        EXPECT_NEAR(s->pose.velocity.z(), .03, 1e-8);
        EXPECT_NEAR(s->pose.base.p.z(), .0003 * i, 1e-8);
      }
      else if (mode == 5)
      {
        EXPECT_TRUE(s->flags & Articulating);
        EXPECT_LT(s->pose.base.p.norm(), 1e-8);
        EXPECT_LT((s->pose.optical.p - Camera(f).p).norm(), 1e-8);
      }
      else
        EXPECT_TRUE(s->flags & Ambiguous);
    }
    EXPECT_GT(seen, 24);
  }
}

TEST(LaptopWindow, ShockAndOutlierBreakRestBeforeExitDwell)
{
  Window candidate(QuietCalibration(), {.corrections = true});
  for (int i = 0; i <= 105; ++i)
  {
    if (i >= 16 && (i - 16) % 5 == 0)
      ASSERT_TRUE(candidate.Observe(Image(At(i - 16))));
    auto f = At(i);
    f.gyro.x() = .001;
    f.force.y() += .005;
    if (i == 102)
      f.force.y() += .3;
    if (i == 103)
    {
      auto bad = Image(At(i - 16), V(.4, 0, 0));
      EXPECT_FALSE(candidate.Observe(bad));
    }
    auto s = candidate.Update(f, f.time);
    if (i < 101)
      continue;
    ASSERT_TRUE(s);
    if (i == 101)
    {
      EXPECT_TRUE(s->pose.rest);
      EXPECT_GT(s->pose.bg.x(), 0);
      EXPECT_GT(s->pose.ba.y(), 0);
    }
    else
    {
      EXPECT_FALSE(s->pose.rest);
      EXPECT_LT(s->pose.base.p.norm(), .01);
      if (i == 103)
        EXPECT_TRUE(s->flags & Rejected);
    }
  }
  auto f = At(120);
  EXPECT_FALSE(candidate.Update(f, f.time));
  EXPECT_FALSE(candidate.Observe(Image(At(105))));
}

TEST(LaptopWindow, BoundedReplayAndLeaseAtDelivery)
{
  Window w(Fixture());
  for (int i = 0; i < 120; ++i)
  {
    auto f = At(i);
    if (i == 116)
      ASSERT_TRUE(w.Observe(Image(At(100))));
    if (i > 100)
      f.force.y() += 1.;
    auto s = w.Update(f, f.time);
    if (i < 116)
      EXPECT_FALSE(s);
    else
    {
      ASSERT_TRUE(s);
      const double dt = (i - 100) * .01;
      EXPECT_NEAR(s->pose.velocity.z(), dt, 1e-9);
      EXPECT_NEAR(s->pose.base.p.z(), .5 * dt * dt, 1e-9);
    }
  }
  EXPECT_FALSE(w.Update(At(120), At(120).time + 1));
  EXPECT_TRUE(w.Flags() & Unsupported);
  auto o = Image(At(105));
  o.epoch = 2;
  EXPECT_FALSE(w.Observe(o));
  EXPECT_FALSE(w.Update(At(122), At(122).time));
  EXPECT_FALSE(w.Observe(Image(At(102))));
  EXPECT_FALSE(w.Update(At(123), At(128).time));
  EXPECT_THROW(Window(Fixture(), {.encoderDelay = 201000000}), std::invalid_argument);
}
TEST(LaptopWindow, RelativeHeadingNeverBridgesOutages)
{
  RelativeAttitude estimate;
  auto a = estimate.Update(origin, At(0).force, V::Zero());
  ASSERT_TRUE(a);
  EXPECT_LT((*a - level).norm(), 1e-9);
  auto b = estimate.Update(origin + 10000000, At(0).force, V::UnitY());
  ASSERT_TRUE(b);
  EXPECT_NEAR(Eigen::AngleAxisd(b->transpose() * level).angle(), .01, 1e-7);
  EXPECT_FALSE(estimate.Update(origin + 100000000, V::Zero(), V::Zero()));
  auto c = estimate.Update(origin + 110000000, At(0).force, V::Zero());
  ASSERT_TRUE(c);
  EXPECT_LT((*c - level).norm(), 1e-9);
}
TEST(LaptopWindow, ArticulationFallsBackAndRecovers)
{
  Window w(QuietCalibration(), {.corrections = true, .adaptive = true});
  auto frame = [](int i)
  {
    auto f = At(i);
    if (i >= 40)
      f.opening += .02;
    return f;
  };
  for (int i = 0; i <= 115; ++i)
  {
    if (i >= 16 && (i - 16) % 5 == 0)
    {
      ASSERT_TRUE(w.Observe(Image(frame(i - 16))));
      auto a = w.Corrected();
      ASSERT_TRUE(a);
      if (i >= 46 && i <= 81)
      {
        EXPECT_TRUE(a->flags & SingleAnchor);
        EXPECT_FALSE(a->pose.rest);
      }
      if (i > 95 || i <= 36)
        EXPECT_FALSE(a->flags & SingleAnchor);
    }
    auto f = frame(i);
    w.Update(f, f.time + 1000);
  }
}

TEST(LaptopWindow, CorrectOnArrivalWithoutLearningTwice)
{
  Window w(QuietCalibration(), {.corrections = true});
  EXPECT_FALSE(w.Corrected());
  for (int i = 0; i <= 101; ++i)
  {
    if (i >= 16 && (i - 16) % 5 == 0)
    {
      auto o = Image(At(i - 16));
      ASSERT_TRUE(w.Observe(o));
      auto a = w.Corrected();
      auto b = w.Corrected();
      ASSERT_TRUE(a && b);
      EXPECT_EQ(a->pose.base.time, At(i - 1).time);
      EXPECT_EQ(a->pose.bg, b->pose.bg);
      if (i >= 80)
        EXPECT_TRUE(a->pose.rest);
    }
    auto f = At(i);
    f.gyro.x() = .001;
    w.Update(f, f.time + 1000);
    EXPECT_FALSE(w.Corrected());
  }
  auto late = Image(At(90));
  ASSERT_TRUE(w.Observe(late));
  EXPECT_FALSE(w.Corrected());
}
} // namespace
