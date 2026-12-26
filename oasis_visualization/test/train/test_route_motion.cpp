/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 */

#include "train/route_motion.hpp"
#include "train/smoother.hpp"

#include <gtest/gtest.h>

using namespace OASIS::TRAIN;

namespace
{
constexpr int64_t start = 1798060616208256938;
constexpr int64_t edge = start + 51000000;
constexpr int64_t finish = start + 378000000;

RouteResponse Survey()
{
  return {"test", 4., {.1, .2, -.1, .0}, 1000000, .05, .12};
}

std::vector<VelocityInterval> Tape()
{
  return {{start, edge, .4, 2., .02}, {edge, finish, .7, 3., .04}};
}
} // namespace

TEST(RouteMotion, IndependentIntegration)
{
  const RouteMotion law("fixture", Tape(), Survey());
  State x{};
  x.mean = {-3.86, .33};
  x.cov = {.02, .01, .01, .1};
  const auto tr = law.Step(x, start, finish);
  const auto y = tr.Advance(x, finish);

  // Independent Euler solve of the mean, variational and Lyapunov ODEs.
  // The entire path stays in cell zero on winding -1, slope 0.1 per s.
  auto ref = x.mean;
  auto j = cv::Matx22d::eye();
  auto q = cv::Matx22d::zeros();
  constexpr double dt = 1e-6;
  for (const auto& p : Tape())
    for (int64_t t = p.begin; t < p.end; t += 1000)
    {
      const cv::Matx22d a(0, 1, .1 * p.rate, -p.rate);
      ref += dt * cv::Vec2d(ref[1], p.rate * (p.target + .1 + .1 * (ref[0] + 4) - ref[1]));
      j += dt * (a * j);
      q += dt * (a * q + q * a.t() + cv::Matx22d(0, 0, 0, p.density));
    }
  EXPECT_LT(cv::norm(y.mean - ref), 1e-6);
  EXPECT_LT(cv::norm(tr.f - j), 2e-6);
  EXPECT_LT(cv::norm(tr.q - q), 1e-7);
  EXPECT_LT(cv::norm(tr.Cross(x) - x.cov * j.t()), 1e-6);
  EXPECT_LT(cv::norm(y.cov - (j * x.cov * j.t() + q)), 1e-6);
  EXPECT_GT(cv::determinant(tr.q), 0);
  x.mean[0] += 8.;
  EXPECT_LT(cv::norm(law.Step(x, start, finish).Advance(x, finish).mean - y.mean - cv::Vec2d(8, 0)),
            1e-12);
}

TEST(RouteMotion, RefusesGapsAndDoesNotLaunchFromRest)
{
  State x{};
  auto tape = Tape();
  RouteMotion model("fixture", tape, Survey());
  const auto a = model.Step(x, start, finish);
  EXPECT_EQ(a.Advance(x, finish).mean, x.mean);
  EXPECT_GT(a.q(1, 1), .12 * .378);
  EXPECT_THROW(model.Step(x, start - 1, edge), std::out_of_range);
  EXPECT_THROW(model.Step(x, edge, start), std::invalid_argument);
  EXPECT_EQ(model.Step(x, edge, edge).f, cv::Matx22d::eye());
  ++tape[1].begin;
  EXPECT_THROW(RouteMotion("test", tape, Survey()).Step(x, start, finish), std::out_of_range);
  auto invalid = Survey();
  invalid.step = 0;
  EXPECT_THROW(RouteMotion("test", tape, invalid), std::invalid_argument);
  invalid = Survey();
  invalid.correction[1] = NAN;
  EXPECT_THROW(RouteMotion("test", tape, invalid), std::invalid_argument);
}

TEST(RouteMotion, DelayedReplacementRewindsBothPasses)
{
  auto model = std::make_shared<RouteMotion>("fixture", Tape(), Survey());
  OpticalHistory ordered(4, {}, model), late(4, {}, model);
  std::array<OpticalEvent, 4> events{};
  for (int i = 0; i < 4; i++)
  {
    auto& e = events[i];
    e.ns = start + 40000000 * i;
    e.source = 4;
    e.count = 1;
    e.peaks[0] = {.98 + .021 * i, .006, .95, .01, 1};
  }
  auto preview = events[1];
  preview.provisional = true;
  events[1].count = 0;
  for (auto& e : events)
    ASSERT_TRUE(ordered.Insert(e));
  for (auto& e : {events[0], preview, events[3], events[2]})
    ASSERT_TRUE(late.Insert(e));
  ASSERT_TRUE(late.Insert(events[1]));
  EXPECT_FALSE(late.Insert(preview));
  auto a = OpticalSmoother::Corrections(ordered, start, 4, finish);
  auto b = OpticalSmoother::Corrections(late, start, 4, finish);
  ASSERT_EQ(a.size(), 3u);
  ASSERT_EQ(b.size(), a.size());
  for (size_t i = 0; i < a.size(); ++i)
  {
    EXPECT_EQ(a[i].smoothed.mean, b[i].smoothed.mean);
    EXPECT_EQ(a[i].nextCross, b[i].nextCross);
  }
  ASSERT_TRUE(late.At(finish));
  EXPECT_EQ(late.At(finish)->observedNs, events.back().ns);
}

#include "train/live_motion.hpp"
#include "train/messages.hpp"

#include <filesystem>

TEST(LiveMotion, CausalTimerPowerInterruptionCoastAndReset)
{
  const auto path = (std::filesystem::path(SurveyPath()).parent_path() / "motor01.json").string();
  LiveMotion model(path, Scene(SurveyPath()).Length());
  EXPECT_THROW(LiveMotion(path, 1.), std::invalid_argument);
  constexpr int64_t t = 2000000000;
  std::vector<uint32_t> scan = {2, 0, 2, 8000, 0,    1320, 3024, 10,   236, 19302, 9062,
                                0, 0, 0, 1160, 3538, 335,  373,  1160, 2,   0,     1253218};
  EXPECT_EQ(model.Timer(scan), 102);
  model.Scan(scan, t + 10000000);
  EXPECT_EQ(model.Mode(t + 10000000), -1);
  for (auto s : {t - 10000000, t + 20000000})
    for (int i = 0; i < 2; ++i)
      model.Meter(i, s, s + 21000000, .2, true);
  scan[1] += 40000;
  scan[3] += 40000;
  model.Scan(scan, t + 50000000);
  EXPECT_EQ(model.Mode(t + 49000000), -1);
  EXPECT_EQ(model.Mode(t + 50000000), 102);
  State x;
  x.mean = {1., .25};
  x.observedNs = t;
  auto prior = model.Step(x, t, t + 90000000).Advance(x, t + 90000000);
  EXPECT_GT(prior.mean[1], .25);
  EXPECT_EQ(prior.observedNs, t);
  EXPECT_GT(cv::determinant(prior.cov), 0);
  EXPECT_EQ(model.Mode(t + 200000000), -1);
  scan[1] += 40000;
  scan[3] += 40000;
  scan[9] = scan[10] = 818;
  model.Scan(scan, t + 90000000);
  EXPECT_EQ(model.Mode(t + 90000000), 0);
  EXPECT_LT(model.Step(x, t + 90000000, t + 150000000).Advance(x, t + 150000000).mean[1], .25);
  EXPECT_EQ(prior.mean, model.Step(x, t, t + 90000000).Advance(x, t + 90000000).mean);
  scan[9] = 19302;
  scan[10] = 9062;
  scan[1] += 40000;
  scan[3] += 40000;
  model.Scan(scan, t + 130000000);
  EXPECT_EQ(model.Mode(t + 130000000), -1);
  scan[10]++;
  EXPECT_EQ(model.Timer(scan), -1);
  model.Clear();
  EXPECT_EQ(model.Mode(t + 50000000), -1);
  EXPECT_EQ(model.Step(x, t, t + 90000000).f, OpticalBaseline.Step(x, t, t + 90000000).f);
}
