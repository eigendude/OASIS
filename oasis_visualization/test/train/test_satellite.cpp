/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/satellite.hpp"

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

namespace
{
using namespace OASIS::TRAIN;
constexpr int64_t start = 1798688046953356302;
constexpr int64_t period = 66666667;
constexpr double length = 8.;

SatelliteSample Sample(int64_t ns, double s = .02)
{
  OpticalEvent e;
  e.ns = ns;
  e.source = SATELLITE;
  e.count = 1;
  e.peaks[0] = {s, .032, .72, .017, FULL_PANEL};
  return {e, start, 10, "720p"};
}

OpticalHistory Primary(double s = 0.)
{
  OpticalHistory h(length);
  OpticalEvent e;
  e.ns = start;
  e.source = 2;
  e.count = 1;
  e.peaks[0] = {s, .006, .9, .010, 1.};
  EXPECT_TRUE(h.Insert(e));
  return h;
}

TEST(Satellite, ExposureJoinRetainsBothClocksAndRejectsUnpairedRows)
{
  auto e = Sample(start + period).event;
  e.receipt = e.ns + 490000000;
  e.ready = e.receipt + 5000000;
  e.done = e.ready + 10000000;
  RegistrationGate::Snapshot pose;
  pose.id = "satellite";
  pose.state = "filtered";
  pose.revision = 10;
  pose.generation = start;
  pose.published = e.ready;
  pose.exposure = pose.support = e.ns;
  pose.seen = 2;
  pose.landmarks = {"tag36h11/0", "tag36h11/8"};
  pose.camera.emplace().covariance = cv::Matx<double, 6, 6>::eye() * .000001;
  const cv::Matx33d k(1164, 0, 639.5, 0, 1164, 359.5, 0, 0, 1);
  const auto lens = SatelliteLens(pose, k, {});
  ASSERT_TRUE(lens);
  const auto bytes = SatelliteWire(e, *lens, pose.Encode(), "survey");
  const auto sample = ReadSatellite(bytes, "survey", e.done + 10000);
  ASSERT_TRUE(sample);
  EXPECT_EQ(sample->event.ns, e.ns);
  EXPECT_EQ(sample->event.receipt, e.receipt);
  EXPECT_DOUBLE_EQ(sample->event.peaks[0].shared, e.peaks[0].shared);
  EXPECT_FALSE(ReadSatellite(bytes, "different", e.done));
  EXPECT_FALSE(ReadSatellite(bytes, "survey", e.ns - 1));
  EXPECT_FALSE(ReadSatellite(bytes, "survey", e.ns + 3000000001LL));
  EXPECT_FALSE(ReadSatellite("{}", "survey", e.done));
  ++pose.exposure;
  ++pose.support;
  EXPECT_FALSE(ReadSatellite(SatelliteWire(e, *lens, pose.Encode(), "survey"), "survey", e.done));
  pose.predicted = true;
  EXPECT_FALSE(SatelliteLens(pose, k, {}));
  pose.predicted = false;
  pose.reset = true;
  EXPECT_FALSE(SatelliteLens(pose, k, {}));
  pose.reset = false;
  pose.moving = true;
  EXPECT_FALSE(SatelliteLens(pose, k, {}));
  pose.moving = false;
  pose.id = "desk";
  EXPECT_FALSE(SatelliteLens(pose, k, {}));
}

TEST(Satellite, LateViewIsBoundedAtTheSeamAndNeverFeedsBack)
{
  auto h = Primary(length - .004);
  SatelliteHistory aux;
  const auto t = start + period;
  auto sample = Sample(t);
  ASSERT_TRUE(aux.Add(Sample(start)));
  ASSERT_TRUE(aux.Add(sample));
  EXPECT_FALSE(aux.Add(sample));
  EXPECT_FALSE(aux.Add(Sample(start)));
  EXPECT_FALSE(h.Insert(sample.event));
  const auto base = h.At(t).value();
  auto view = base;
  const auto shift = aux.Apply(h, length, t, view);
  ASSERT_TRUE(shift);
  EXPECT_GT(*shift, 0);
  EXPECT_LE(*shift, .001);
  EXPECT_LE(*shift, .02 * std::sqrt(base.cov(0, 0)));
  EXPECT_GE(view.cov(0, 0), base.cov(0, 0));
  EXPECT_LE(view.cov(0, 0), 1.040401 * base.cov(0, 0));
  EXPECT_EQ(view.mean[1], base.mean[1]);
  EXPECT_EQ(view.observedNs, base.observedNs);
  EXPECT_EQ(view.views, base.views | SATELLITE);
  EXPECT_FALSE(aux.Apply(h, length, t, view));
  EXPECT_EQ(h.At(t)->mean, base.mean);
  EXPECT_EQ(h.At(t)->cov, base.cov);
  EXPECT_EQ(h.At(t)->views, 2);
  auto later = h.At(t + 100000000).value();
  EXPECT_FALSE(aux.Apply(h, length, t + 100000000, later));
  EXPECT_FALSE(h.At(t + 800000000));
  OpticalHistory lost(length);
  auto copy = base;
  EXPECT_FALSE(aux.Apply(lost, length, t, copy));
}

TEST(Satellite, SingleStripeRequiresContinuousRegistrationAndCannotAccumulate)
{
  SatelliteHistory aux;
  auto miss = Sample(start);
  miss.event.count = 0;
  ASSERT_TRUE(aux.Add(miss));
  const auto t = start + period;
  ASSERT_TRUE(aux.Add(Sample(t)));
  auto h = Primary();
  const auto base = h.At(t).value();
  for (int i = 0; i < 100; ++i)
  {
    auto view = h.At(t).value();
    const auto shift = aux.Apply(h, length, t, view);
    ASSERT_TRUE(shift);
    EXPECT_LE(std::abs(view.mean[0] - base.mean[0]), .001);
    EXPECT_EQ(h.At(t)->cov, base.cov);
  }
  auto timedOut = h.At(t + period).value();
  auto late = Sample(t + period);
  ASSERT_TRUE(aux.Add(late));
  EXPECT_FALSE(aux.Apply(h, length, late.event.ns, timedOut));
  EXPECT_EQ(timedOut.views, 2);
}

TEST(Satellite, WeakConflictingAndDisconnectedInputsLeaveTheViewIntact)
{
  auto h = Primary();
  const auto t = start + period;
  auto test = [&](SatelliteSample a, SatelliteSample b)
  {
    SatelliteHistory aux;
    ASSERT_TRUE(aux.Add(a));
    ASSERT_TRUE(aux.Add(b));
    auto view = h.At(t).value();
    const auto original = view;
    EXPECT_FALSE(aux.Apply(h, length, t, view));
    EXPECT_EQ(view.mean, original.mean);
    EXPECT_EQ(view.cov, original.cov);
    EXPECT_EQ(view.views, original.views);
  };
  const auto a = Sample(start);
  const auto b = Sample(t);
  for (double s : {.033, 3., std::numeric_limits<double>::quiet_NaN()})
    test(a, Sample(t, s));
  test(Sample(start, length - .01), b);
  auto weak = b;
  weak.event.peaks[0].support = .5;
  test(a, weak);
  weak = b;
  weak.event.peaks[0].shared = .1;
  test(a, weak);
  weak = b;
  weak.event.count = 2;
  test(a, weak);
  weak = b;
  weak.event.count = 0;
  test(a, weak);
  weak = b;
  ++weak.generation;
  test(a, weak);
  weak = b;
  ++weak.revision;
  test(a, weak);
  weak = b;
  weak.calibration = "other";
  test(a, weak);
}
} // namespace
