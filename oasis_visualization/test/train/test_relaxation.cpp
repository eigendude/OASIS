/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 */

#include "train/relaxation.hpp"
#include "train/smoother.hpp"

#include <array>
#include <memory>

#include <gtest/gtest.h>

using namespace OASIS::TRAIN;

TEST(VelocityRelaxation, PartitionAndJacobian)
{
  constexpr int64_t t = 1798060616208256938;
  VelocityRelaxation model("fixture", {{t, t + 1, .3, 3, .1},
                                       {t + 1, t + 50000000, .7, 1.9, .3},
                                       {t + 50000000, t + 900000000, .5, 6, .04}});
  State x{};
  x.mean = {.25, -.3};
  x.cov = {.01, -.02, -.02, .1};
  auto step = model.Step(x, t, t + 900000000);
  auto end = step.Advance(x, t + 900000000);
  for (auto cut : {1, 2, 100000, 49999999, 50000000, 702000000})
  {
    auto mid = model.Step(x, t, t + cut).Advance(x, t + cut);
    auto right = model.Step(mid, t + cut, t + 900000000);
    auto other = right.Advance(mid, t + 900000000);
    EXPECT_LT(cv::norm(other.cov - end.cov), 1e-13);
    EXPECT_LT(cv::norm(other.mean - end.mean), 1e-13);
  }
  for (int j = 0; j < 2; ++j)
  {
    auto y = x;
    y.mean[j] += 1e-6;
    auto delta = model.Step(y, t, t + 900000000).Advance(y, t + 900000000).mean - end.mean;
    EXPECT_LT(cv::norm(delta / 1e-6 - step.f.col(j)), 1e-9);
  }
  EXPECT_LT(cv::norm(step.Cross(x) - x.cov * step.f.t()), 1e-15);
  EXPECT_GT(cv::determinant(step.q), 0);
}

TEST(VelocityRelaxation, SupportAndBaseline)
{
  VelocityRelaxation model(
      "fixture", {{10, 500000010, 2, 0, .65 * .65 * .05}, {500000011, 600000000, 0, 1, .05}});
  State x{};
  auto step = model.Step(x, 10, 500000010);
  EXPECT_LT(cv::norm(step.q - OpticalBaseline.Step(x, 10, 500000010).q), 1e-16);
  EXPECT_EQ(step.f, OpticalBaseline.Step(x, 10, 500000010).f);
  EXPECT_EQ(step.offset, cv::Vec2d());
  EXPECT_EQ(model.Step(x, 10, 10).q, cv::Matx22d::zeros());
  EXPECT_THROW(model.Step(x, 9, 11), std::out_of_range);
  EXPECT_THROW(model.Step(x, 10, 500000012), std::out_of_range);
  EXPECT_THROW(model.Step(x, 11, 10), std::invalid_argument);
  EXPECT_THROW(VelocityRelaxation("bad", {{0, 5, 0, 1, .1}, {4, 7, 0, 2, 0}}),
               std::invalid_argument);
  EXPECT_THROW(VelocityRelaxation("bad", {{0, 1, NAN, 1, 0}}), std::invalid_argument);
}

TEST(VelocityRelaxation, RewindUsesBothIntervalsInTheBackwardPass)
{
  constexpr int64_t t = 1798060616208256938;
  const auto model = std::make_shared<VelocityRelaxation>(
      "test", std::vector<VelocityInterval>{{t, t + 50000000, .2, 2., .02},
                                            {t + 50000000, t + 200000000, .6, 5., .03}});
  OpticalHistory ordered(10., {}, model), delayed(10., {}, model), baseline(10.);
  std::array<OpticalEvent, 3> observations{};
  for (int i = 0; i < 3; ++i)
  {
    auto& e = observations[i];
    e.ns = t + 40000000 * i;
    e.source = 4;
    e.peaks[0] = {1. + .001 * i, .006, .95, .010, 1};
    e.count = 1;
    ASSERT_TRUE(ordered.Insert(e));
  }
  for (int i : {0, 2, 1})
    ASSERT_TRUE(delayed.Insert(observations[i]));
  auto a = OpticalSmoother::Corrections(ordered, t, 4, observations[2].ns);
  auto b = OpticalSmoother::Corrections(delayed, t, 4, observations[2].ns);
  ASSERT_EQ(a.size(), 3u);
  ASSERT_EQ(b.size(), a.size());
  EXPECT_EQ(baseline.Motion().Id(), "optical-cv-v1");
  EXPECT_EQ(a.front().smoothed.mean, b.front().smoothed.mean);
  ASSERT_TRUE(a[1].nextCross.has_value());
  EXPECT_EQ(a[1].nextCross, b[1].nextCross);
  EXPECT_LT(cv::norm(*a[1].nextCross - a[2].smoothed.cov * a[1].gain.t()), 1e-14);
  const auto expected = model->Step(a.back().filtered, observations[2].ns, t + 120000000);
  ASSERT_TRUE(delayed.At(t + 120000000));
  EXPECT_LT(cv::norm(delayed.At(t + 120000000)->mean -
                     expected.Advance(a.back().filtered, t + 120000000).mean),
            1e-14);
}
