/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/optical.hpp"
#include "train/optical_trace.hpp"
#include "train/vision.hpp"

#include <algorithm>
#include <concepts>
#include <random>

#include <gtest/gtest.h>
using namespace OASIS::TRAIN;
namespace
{
constexpr double length = 9.909238596595;
constexpr int64_t start = 1797919792711692016;
OpticalEvent Image(int ms, double s, uint8_t source = 4)
{
  OpticalEvent e;
  e.ns = start + ms * 1000000LL;
  e.source = source;
  e.peaks[0] = {s, .006, .95, .010, 1};
  e.count = 1;
  return e;
}
template<class T>
concept AcceptsDrive = requires(T t, Drive d) { t.Input(d); };
static_assert(!AcceptsDrive<OpticalHistory>);
TEST(Optical, DiagnosticReasonsPreserveSuppressionAndHistory)
{
  OpticalHistory h(length);
  const char* reason{};
  EXPECT_FALSE(h.At(start, &reason));
  EXPECT_STREQ(reason, "no-history");
  auto e = Image(0, .125, 1);
  e.count = 0;
  ASSERT_TRUE(h.Insert(e));
  EXPECT_FALSE(h.At(start, &reason));
  EXPECT_STREQ(reason, "uninitialized");
  e = Image(50, .125, 1);
  ASSERT_TRUE(h.Insert(e));
  EXPECT_TRUE(h.At(e.ns, &reason));
  EXPECT_STREQ(reason, "publish");
  EXPECT_FALSE(h.At(e.ns + 260000000, &reason));
  EXPECT_STREQ(reason, "station-window");
  EXPECT_FALSE(h.At(e.ns + 751000000, &reason));
  EXPECT_STREQ(reason, "expired");
  EXPECT_EQ(h.Latest(), e.ns);
  EXPECT_FALSE(h.Insert(e));
  EXPECT_TRUE(h.Insert(Image(25, .14, 1)));
  EXPECT_EQ(h.Latest(), e.ns);
}
TEST(Optical, RangeTracePreservesRunsAndMiss)
{
  auto e = Image(0, 1., 8);
  e.count = 0;
  e.corridor = std::make_shared<Strip>(Strip{{0, 0, 0}, {0, 0, 0}, {.5, .25, 1}});
  OpticalHistory h(length);
  ASSERT_TRUE(h.Insert(e));
  auto row = TraceEvent(e, "insert", 0, h.Find(e.ns, 8));
  EXPECT_NE(row.find("insert 0 range -1"), std::string::npos);
  EXPECT_TRUE(row.ends_with(" strip 3 2 0 0 0 1 0.5 0.25 1"));
}
TEST(Optical, PartialStripeCannotEstablishIdentity)
{
  OpticalHistory history(length);
  for (int i = 0; i < 12; ++i)
  {
    auto e = Image(i * 50, 2. + .012 * i);
    e.peaks[0] = {e.peaks[0].s, .013, .78, .060, 7. / 12.};
    ASSERT_TRUE(history.Insert(e));
    EXPECT_FALSE(history.At(e.ns));
  }
  auto clear = Image(650, 2.4);
  clear.peaks[0].support = 8. / 12.;
  ASSERT_TRUE(history.Insert(clear));
  ASSERT_TRUE(history.At(clear.ns));
  EXPECT_DOUBLE_EQ(history.At(clear.ns)->mean[0], 2.4);
}

TEST(Optical, Delayed)
{
  std::vector<OpticalEvent> tape;
  for (int ms = 0; ms <= 2400; ms += 15)
    tape.push_back(Image(ms, std::fmod(length - .25 + .00051079 * ms, length), ms % 2 ? 4 : 2));
  OpticalHistory ordered(length), delayed(length);
  for (auto& e : tape)
    ASSERT_TRUE(ordered.Insert(e));
  auto last = tape.back().ns;
  std::reverse(tape.begin(), tape.end());
  for (auto& e : tape)
  {
    ASSERT_TRUE(delayed.Insert(e));
    ASSERT_FALSE(delayed.Insert(e));
  }
  for (int ms : {0, 150, 1545, 2400})
  {
    auto a = ordered.At(last - ms * 1000000LL), b = delayed.At(last - ms * 1000000LL);
    ASSERT_TRUE(a && b);
    EXPECT_LT(cv::norm(a->mean - b->mean), 1e-12);
    EXPECT_LT(cv::norm(a->cov - b->cov), 1e-12);
  }
  EXPECT_NEAR(delayed.At(last)->mean[1], .51079, .01);
  EXPECT_GT(delayed.At(last)->mean[0], length);
  EXPECT_FALSE(delayed.At(start - 1));
  EXPECT_FALSE(delayed.Insert(Image(-1000, .1)));
}
TEST(Optical, StationAndLoss)
{
  OpticalHistory h(length);
  EXPECT_FALSE(h.Insert(Image(0, .52, 1)));
  ASSERT_TRUE(h.Insert(Image(0, length - .05, 1)));
  EXPECT_TRUE(h.At(start + 100000000));
  EXPECT_FALSE(h.At(start + 300000000));
  EXPECT_TRUE(h.Insert(Image(2500, 6, 2)));
  EXPECT_FALSE(h.Find(start + 2500000000LL, 2)->winding);
  EXPECT_EQ(h.At(start + 2500000000LL)->observedNs, start + 2500000000LL);
}
TEST(Optical, MissingAmbiguousAndRelocated)
{
  OpticalHistory h(length);
  auto e = Image(0, .5);
  e.count = 2;
  e.peaks[1] = e.peaks[0];
  e.peaks[1].s = 5;
  h.Insert(e);
  EXPECT_FALSE(h.At(start));
  h.Insert(Image(50, .6));
  h.Insert(Image(120, 4.3));
  EXPECT_LT(h.At(start + 120000000)->mean[0], 1.);
  h.Insert(Image(240, .55));
  h.Insert(Image(310, .51));
  EXPECT_LT(h.At(start + 310000000)->mean[1], 0);
  h.Insert(Image(700, 5));
  h.Insert(Image(770, 5));
  EXPECT_DOUBLE_EQ(h.At(start + 770000000)->mean[0], 5);
}
TEST(Optical, DepthCannotSupplyIdentity)
{
  OpticalHistory h(length);
  auto d = Image(0, 4.3, 8);
  d.corridor = std::make_shared<Strip>(826, Slice{0, 1, 1});
  auto color = Image(30, 4.3, 2);
  h.Insert(color);
  ASSERT_TRUE(h.At(color.ns));
  h.Insert(d);
  EXPECT_FALSE(h.At(color.ns));
  h.Insert(Image(100, 4.3, 4));
  EXPECT_TRUE(h.At(start + 100000000));
  EXPECT_EQ(h.Find(color.ns, 2)->selected, -1);
}
TEST(Optical, BoundedAndShared)
{
  OpticalHistory h(length);
  for (int i = 0; i < 600; i++)
  {
    auto e = Image(i, .5);
    h.Insert(e);
    auto result = h.Find(e.ns, e.source);
    ASSERT_TRUE(result);
    ASSERT_EQ(result->selected, 0);
    EXPECT_GE(h.At(e.ns)->cov(0, 0), .0001);
  }
  EXPECT_LE(h.Size(), 384u);
}
TEST(Optical, FlowPairInvalidatedOnReplay)
{
  OpticalHistory h(length);
  auto e = Image(120, .12);
  e.from = start;
  e.speed = .2;
  e.speedScale = .02;
  h.Insert(Image(0, .09));
  h.Insert(e);
  EXPECT_EQ(h.Find(e.ns, 4)->flowStart, start);
  auto miss = Image(55, 0);
  miss.count = 0;
  h.Insert(miss);
  EXPECT_EQ(h.Find(e.ns, 4)->flowStart, 0);
}
} // namespace

TEST(Optical, EndOnAlias)
{
  OpticalHistory h(length);
  h.Insert(Image(0, .128, 1));
  auto e = Image(70, .288, 4);
  e.peaks[0].shared = .124;
  e.peaks[0].scale = .032;
  h.Insert(e);
  EXPECT_EQ(h.Find(e.ns, 4)->selected, -1);
  EXPECT_EQ(h.At(e.ns)->observedNs, start);
}

TEST(Optical, JitterAndLongStall)
{
  std::vector<OpticalEvent> events;
  OpticalHistory ordered(length), mixed(length);
  for (int i = 0; i < 240; i++)
  {
    auto e = Image(15 * i, 2. + .00051079 * i * 15, i % 2 ? 2 : 4);
    events.push_back(e);
    ASSERT_TRUE(ordered.Insert(e));
  }
  std::mt19937 rng(17);
  for (size_t i = 0; i < events.size(); i += 120)
    std::shuffle(events.begin() + i, events.begin() + i + 120, rng);
  for (auto& e : events)
    ASSERT_TRUE(mixed.Insert(e));
  const int64_t now = start + 3585000000LL;
  auto a = ordered.At(now), b = mixed.At(now);
  ASSERT_TRUE(a && b);
  EXPECT_LT(cv::norm(a->mean - b->mean), 1e-12);
  EXPECT_LT(cv::norm(a->cov - b->cov), 1e-12);
  EXPECT_FALSE(mixed.At(now + 1545000000LL));
  EXPECT_FALSE(mixed.Insert(Image(2, 5)));
  EXPECT_TRUE(mixed.Insert(Image(9500, 1.6)));
  EXPECT_FALSE(mixed.Find(start + 9500000000LL, 4)->winding);
}

TEST(Optical, SharedCalibrationAndStationary)
{
  OpticalHistory h(length);
  for (int i = 0; i < 40; i++)
  {
    auto e = Image(i * 60, 8.07, 2);
    e.peaks[0].shared = .27;
    ASSERT_TRUE(h.Insert(e));
    auto result = h.At(e.ns);
    ASSERT_TRUE(result);
    EXPECT_GE(result->cov(0, 0), .27 * .27);
    EXPECT_DOUBLE_EQ(result->mean[1], 0.);
  }
}

TEST(Optical, EmptyCorridorAndMissingRanges)
{
  OpticalHistory h(length);
  auto z = Image(0, 4.3, 8);
  z.corridor = std::make_shared<Strip>(826, Slice{0., 0., .99});
  h.Insert(z);
  h.Insert(Image(50, 4.3, 2));
  EXPECT_FALSE(h.At(start + 50000000));
  EXPECT_STREQ(h.Find(start + 50000000, 2)->reason, "range-veto");
  h.Insert(Image(150, 4.3, 2));
  EXPECT_TRUE(h.At(start + 150000000));
}

TEST(Optical, WeakStationaryAlias)
{
  OpticalHistory h(length);
  auto e = Image(0, 4.722, 2);
  e.peaks[0].score = .657;
  ASSERT_TRUE(h.Insert(e));
  EXPECT_FALSE(h.At(e.ns));
  EXPECT_STREQ(h.Find(e.ns, 2)->reason, "weak");
  auto z = Image(30, 4.72, 8);
  z.corridor = std::make_shared<Strip>(826, Slice{.8, 0, .96});
  h.Insert(z);
  e.ns += 60000000;
  h.Insert(e);
  EXPECT_TRUE(h.At(e.ns));
}

TEST(Optical, RangeContinuation)
{
  OpticalHistory h(length);
  auto range = [](int ms, double s)
  {
    auto e = Image(ms, s, 8);
    e.peaks[0].support = 72;
    e.corridor = std::make_shared<Strip>(826, Slice{.75, 0, .95});
    return e;
  };
  h.Insert(range(0, 4.2));
  h.Insert(range(35, 4.21));
  EXPECT_FALSE(h.At(start + 35000000));
  h.Insert(Image(50, 4.21, 2));
  for (int i = 2; i < 12; i++)
    h.Insert(range(35 * i, 4.21 + .004 * i));
  const auto current = start + 385000000;
  ASSERT_TRUE(h.At(current));
  EXPECT_EQ(h.At(current)->views, 8);
  EXPECT_EQ(h.At(current)->observedNs, current);
  h.Insert(range(420, 5.5));
  EXPECT_EQ(h.At(start + 420000000)->observedNs, current);
  auto color = Image(365, 4.25, 4);
  h.Insert(color);
  EXPECT_EQ(h.At(current)->observedNs, color.ns);
  EXPECT_EQ(h.Find(current, 8)->selected, -1);
}

TEST(Optical, PanelCalibrationUsesExposureOrder)
{
  const std::array<double, 9> fit{-.14, .26, .16, -.015, -.05, -.09, -.01, -.06, -.08};
  OpticalHistory ordered(length, fit), delayed(length, fit);
  auto a = Image(0, .04, 2), b = Image(65, .07, 2), c = Image(130, .10, 2);
  for (auto e : {a, b, c})
    ASSERT_TRUE(ordered.Insert(e));
  for (auto e : {c, a, b})
    ASSERT_TRUE(delayed.Insert(e));
  ASSERT_TRUE(ordered.At(c.ns));
  ASSERT_TRUE(delayed.At(c.ns));
  EXPECT_EQ(ordered.At(c.ns)->mean, delayed.At(c.ns)->mean);
  EXPECT_EQ(ordered.At(c.ns)->cov, delayed.At(c.ns)->cov);
  EXPECT_LT(delayed.Find(c.ns, 2)->adjustment, -.015);
  EXPECT_GT(delayed.Find(c.ns, 2)->sensitivity, 0.);
  EXPECT_GT(cv::determinant(delayed.At(c.ns)->cov), 0.);
  EXPECT_EQ(delayed.At(c.ns)->observedNs, c.ns);
  ASSERT_TRUE(delayed.At(a.ns));
  const auto first = *delayed.At(a.ns);
  EXPECT_NEAR(first.cov(0, 1), .09 * first.cov(1, 1), 1e-12);
  EXPECT_NEAR(first.mean[0], .04 + .015 + .05 * .04, 1e-12);
  EXPECT_FALSE(delayed.Insert(c));
  auto other = Image(1500, 5., 2);
  ASSERT_TRUE(delayed.Insert(other));
  ASSERT_TRUE(delayed.Insert(Image(1570, 4.98, 2)));
  EXPECT_EQ(delayed.Find(start + 1570000000, 2)->adjustment, 0.);
  EXPECT_LT(delayed.At(start + 1570000000)->mean[1], 0.);
}

TEST(Optical, RejectInvalidCalibration)
{
  std::array<double, 9> invalid{};
  EXPECT_THROW(OpticalHistory(length, invalid), std::invalid_argument);
  invalid = {-.14, .26, .16, -.015, -.05, -.09, -.01, -.06, NAN};
  EXPECT_THROW(OpticalHistory(length, invalid), std::invalid_argument);
  invalid[8] = 0.;
  invalid[4] = 1.;
  EXPECT_THROW(OpticalHistory(length, invalid), std::invalid_argument);
}
