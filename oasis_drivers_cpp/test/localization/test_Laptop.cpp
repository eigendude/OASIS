/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "imu/spu/Decode.hpp"
#include "localization/Laptop.hpp"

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
} // namespace
