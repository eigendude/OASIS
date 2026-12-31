/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "estop/estop_visualizer.hpp"

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

using namespace std::chrono_literals;
using namespace OASIS::Visualization;

namespace
{
using Clock = std::chrono::steady_clock;

Clock::time_point At(int milliseconds)
{
  return Clock::time_point{} + std::chrono::milliseconds(milliseconds);
}

auto Sample(EstopVisualizer& visualizer, float volts, int milliseconds)
{
  return visualizer.Update(volts, At(milliseconds), At(milliseconds));
}

TEST(EstopVisualizerTest, ResolvesSingleTapOnlyAfterWindowAndKeepsDoubleTapExclusive)
{
  EstopVisualizer visualizer({1.8F, 2.1F, 40ms});
  Sample(visualizer, 0.8F, 0);
  EXPECT_EQ(Sample(visualizer, 0.8F, 40), TapGesture::None);
  Sample(visualizer, 2.9F, 100);
  Sample(visualizer, 2.9F, 140);
  EXPECT_EQ(Sample(visualizer, 2.9F, 389), TapGesture::None);
  EXPECT_FALSE(visualizer.Active());
  EXPECT_EQ(Sample(visualizer, 2.9F, 390), TapGesture::SingleTap);
  ASSERT_TRUE(visualizer.Active());

  for (const int spacing : {304, 350})
  {
    const int first = spacing == 304 ? 1000 : 2000;
    Sample(visualizer, 0.8F, first);
    Sample(visualizer, 0.8F, first + 40);
    Sample(visualizer, 2.9F, first + 100);
    Sample(visualizer, 2.9F, first + 140);
    Sample(visualizer, 0.8F, first + spacing);
    EXPECT_EQ(Sample(visualizer, 0.8F, first + spacing + 40), TapGesture::DoubleTap);
    EXPECT_TRUE(visualizer.Active());
    Sample(visualizer, 2.9F, first + 450);
    Sample(visualizer, 2.9F, first + 490);
    EXPECT_EQ(Sample(visualizer, 2.9F, first + 800), TapGesture::None);
  }
}

TEST(EstopVisualizerTest, LateSecondPressStartsNewSingleAndLossCancelsPendingGesture)
{
  EstopVisualizer visualizer({1.8F, 2.1F, 40ms});
  Sample(visualizer, 0.8F, 0);
  Sample(visualizer, 0.8F, 40);
  Sample(visualizer, 2.9F, 100);
  Sample(visualizer, 2.9F, 140);
  Sample(visualizer, 0.8F, 351);
  EXPECT_EQ(Sample(visualizer, 0.8F, 391), TapGesture::SingleTap);
  ASSERT_TRUE(visualizer.Active());
  EXPECT_EQ(Sample(visualizer, std::numeric_limits<float>::infinity(), 750), TapGesture::None);
  EXPECT_EQ(visualizer.Update(2.9F, At(740), At(1241)), TapGesture::None);
  EXPECT_EQ(Sample(visualizer, 2.9F, 1300), TapGesture::None);
  EXPECT_TRUE(visualizer.Active());
}

TEST(EstopVisualizerTest, DebouncesBothEdgesAndRequiresReleaseBeforeRetoggling)
{
  EstopVisualizer visualizer;
  Sample(visualizer, 0.8F, 0);
  Sample(visualizer, 1.0F, 150);
  Sample(visualizer, 0.8F, 200);
  Sample(visualizer, 0.8F, 399);
  EXPECT_FALSE(visualizer.Active());
  Sample(visualizer, 0.8F, 400);
  EXPECT_FALSE(visualizer.Active());
  Sample(visualizer, 0.8F, 650);
  Sample(visualizer, 1.2F, 700);
  EXPECT_EQ(Sample(visualizer, 1.2F, 750), TapGesture::SingleTap);
  Sample(visualizer, 1.1F, 899);
  Sample(visualizer, 1.2F, 950);
  Sample(visualizer, 0.8F, 1149);
  Sample(visualizer, 0.8F, 1400);
  EXPECT_TRUE(visualizer.Active());
  Sample(visualizer, 1.2F, 1450);
  Sample(visualizer, 1.2F, 1650);
  Sample(visualizer, 1.05F, 1700);
  Sample(visualizer, 0.8F, 1750);
  Sample(visualizer, 0.8F, 1950);
  Sample(visualizer, 0.8F, 2300);
  EXPECT_FALSE(visualizer.Active());
}

TEST(EstopVisualizerTest, MissingInvalidAndStaleSamplesCannotCompleteAnEdge)
{
  EstopVisualizer visualizer;
  Sample(visualizer, 0.0F, 0);
  Sample(visualizer, std::numeric_limits<float>::quiet_NaN(), 100);
  Sample(visualizer, std::numeric_limits<float>::infinity(), 200);
  visualizer.Update(0.0F, At(250), At(1000));
  visualizer.Update(0.0F, At(1100), At(1000));
  EXPECT_FALSE(visualizer.Active());
  Sample(visualizer, 0.0F, 1100);
  Sample(visualizer, 0.0F, 1000);
  EXPECT_FALSE(visualizer.Active());
  Sample(visualizer, 0.0F, 1300);
  Sample(visualizer, 0.0F, 1650);
  ASSERT_TRUE(visualizer.Active());
  Sample(visualizer, 1.2F, 1750);
  Sample(visualizer, 1.2F, 4000);
  Sample(visualizer, 0.0F, 4100);
  Sample(visualizer, 0.0F, 4300);
  EXPECT_TRUE(visualizer.Active());
  EXPECT_GT(visualizer.Render(At(10650), false)[0], 0.99);
}

TEST(EstopVisualizerTest, PulseIsSynchronousOrComplementaryAcrossIrregularFrames)
{
  EstopVisualizer visualizer;
  EXPECT_EQ(visualizer.Render(At(420), true), (Brightness{}));
  Sample(visualizer, 0.9F, 0);
  Sample(visualizer, 0.9F, 200);
  Sample(visualizer, 0.9F, 550);
  for (const int elapsed : {0, 117, 500, 1000, 1500, 2000, 42117})
  {
    const auto time = At(550 + elapsed);
    const auto discovery = visualizer.Render(time, false);
    const auto mapped = visualizer.Render(time, true);
    const double expected = (1.0 - std::cos(elapsed * std::acos(-1.0) / 1000.0)) / 2.0;
    EXPECT_NEAR(discovery[0], expected, 1e-12);
    EXPECT_EQ(discovery[0], discovery[1]);
    EXPECT_EQ(discovery[0], discovery[2]);
    EXPECT_EQ(mapped[0], discovery[0]);
    EXPECT_EQ(mapped[0], mapped[2]);
    EXPECT_DOUBLE_EQ(mapped[1], 1.0 - mapped[0]);
  }
}

TEST(EstopVisualizerTest, UsesCalibratedThresholdsDebounceAndPeriod)
{
  EstopVisualizer visualizer({2.0F, 2.5F, 50ms, 300ms, 4.0});
  Sample(visualizer, 1.8F, 0);
  Sample(visualizer, 1.8F, 50);
  Sample(visualizer, 1.8F, 300);
  Sample(visualizer, 1.8F, 400);
  ASSERT_TRUE(visualizer.Active());
  EXPECT_NEAR(visualizer.Render(At(1400), false)[0], 0.5, 1e-12);
  EXPECT_THROW(EstopVisualizer({2.0F, 1.0F}), std::invalid_argument);
  EXPECT_THROW(EstopVisualizer({1.0F, 1.1F, 200ms, 0ms}), std::invalid_argument);
}

TEST(EstopVisualizerTest, SweepSlowsAtEachEndAndMovesFastestThroughCenter)
{
  EstopConfig config;
  config.period_seconds = EstopConfig::sweep_period_seconds;
  EstopVisualizer visualizer(config);
  const auto render = [&](int ms) { return visualizer.Render(At(ms), EstopMode::Sweep); };
  EXPECT_EQ(render(0), Brightness{});
  visualizer.SetActive(true, At(100));
  // At one eighth of a cycle the displacement is cos(pi / 4) pair spacings
  const double offset = std::sqrt(0.5);
  const std::array<Brightness, 8> expected{{
      {1.0, 0.0, 0.0},
      {offset, 1.0 - offset, 0.0},
      {0.0, 1.0, 0.0},
      {0.0, 1.0 - offset, offset},
      {0.0, 0.0, 1.0},
      {0.0, 1.0 - offset, offset},
      {0.0, 1.0, 0.0},
      {offset, 1.0 - offset, 0.0},
  }};
  for (const int cycle : {0, 1, 107})
    for (std::size_t step = 0; step < expected.size(); ++step)
    {
      const auto duty = render(100 + 480 * cycle + 60 * step);
      for (std::size_t i = 0; i < duty.size(); ++i)
        EXPECT_NEAR(duty[i], expected[step][i], 1e-12);
    }
  // Compare the distance traveled in successive 20 ms display frames
  const auto position = [&](int t)
  {
    const auto duty = render(t);
    return duty[2] - duty[0];
  };
  for (const int turn : {340, 580})
  {
    double previous = 0.0;
    for (int dt = 20; dt <= 120; dt += 20)
    {
      EXPECT_NEAR(position(turn - dt), position(turn + dt), 1e-12);
      const double step = std::abs(position(turn + dt) - position(turn + dt - 20));
      EXPECT_GT(step, previous);
      previous = step;
    }
  }
  for (int t = 100; t < 580; ++t)
  {
    const auto duty = render(t);
    EXPECT_NEAR(duty[0] + duty[1] + duty[2], 1.0, 1e-12);
    EXPECT_EQ(duty[0] * duty[2], 0.0);
  }
}

TEST(EstopVisualizerTest, TapFadesFromCurrentSweepPositionAndNextTapStartsLeft)
{
  EstopVisualizer visualizer({1.8F, 2.1F, 40ms, 500ms, EstopConfig::sweep_period_seconds});
  visualizer.SetActive(true, At(0));
  Sample(visualizer, 0.8F, 30);
  Sample(visualizer, 0.8F, 70);
  Sample(visualizer, 2.9F, 100);
  Sample(visualizer, 2.9F, 140);
  const auto before = visualizer.Render(At(420), EstopMode::Sweep);
  ASSERT_EQ(Sample(visualizer, 2.9F, 420), TapGesture::SingleTap);
  const auto faded = visualizer.Render(At(520), EstopMode::Sweep);
  for (std::size_t i = 0; i < faded.size(); ++i)
    EXPECT_NEAR(faded[i], 0.5 * before[i], 1e-12);
  EXPECT_EQ(visualizer.Render(At(620), EstopMode::Sweep), Brightness{});
  Sample(visualizer, 0.8F, 700);
  Sample(visualizer, 0.8F, 740);
  ASSERT_EQ(Sample(visualizer, 2.9F, 1090), TapGesture::SingleTap);
  EXPECT_EQ(visualizer.Render(At(1090), EstopMode::Sweep), (Brightness{1.0, 0.0, 0.0}));
}

TEST(EstopVisualizerTest, HelipadPulsesBothOuterPairsThenCenterAtTheMcuCadence)
{
  EstopConfig config;
  config.period_seconds = EstopConfig::helipad_period_seconds;
  EstopVisualizer visualizer(config);
  EXPECT_EQ(visualizer.Render(At(100), EstopMode::Helipad), (Brightness{}));
  Sample(visualizer, 0.8F, 0);
  Sample(visualizer, 0.8F, 200);
  Sample(visualizer, 0.8F, 550);
  for (const int elapsed : {0, 117, 150, 300, 450, 599, 600, 697, 900, 1199, 1200, 42117})
  {
    const int ms = elapsed % 1200;
    const double pulse = std::sin(std::acos(-1.0) * (ms % 600) / 600.0);
    const auto duty = visualizer.Render(At(550 + elapsed), EstopMode::Helipad);
    EXPECT_EQ(duty[0], duty[2]);
    EXPECT_NEAR(duty[0], ms < 600 ? pulse : 0.0, 1e-12);
    EXPECT_NEAR(duty[1], ms >= 600 ? pulse : 0.0, 1e-12);
  }
}

TEST(EstopVisualizerTest, HelipadStopFadesTheCurrentPulseOverTwoHundredMilliseconds)
{
  for (const int stop : {870, 990, 1440, 1590})
  {
    EstopVisualizer visualizer({1.8F, 2.1F, 40ms, 500ms, EstopConfig::helipad_period_seconds});
    Sample(visualizer, 0.8F, 0);
    Sample(visualizer, 0.8F, 40);
    Sample(visualizer, 2.9F, 100);
    Sample(visualizer, 2.9F, 140);
    ASSERT_EQ(Sample(visualizer, 2.9F, 390), TapGesture::SingleTap);
    Sample(visualizer, 0.8F, stop - 390);
    Sample(visualizer, 0.8F, stop - 350);
    const auto before = visualizer.Render(At(stop), EstopMode::Helipad);
    ASSERT_EQ(Sample(visualizer, 2.9F, stop), TapGesture::SingleTap);
    ASSERT_FALSE(visualizer.Active());
    for (const int elapsed : {0, 13, 50, 100, 199, 200, 521})
    {
      const double remaining = elapsed < 200 ? (200 - elapsed) / 200.0 : 0.0;
      const auto faded = visualizer.Render(At(stop + elapsed), EstopMode::Helipad);
      for (std::size_t group = 0; group < before.size(); ++group)
        EXPECT_NEAR(faded[group], before[group] * remaining, 1e-12);
    }
  }
}
} // namespace
