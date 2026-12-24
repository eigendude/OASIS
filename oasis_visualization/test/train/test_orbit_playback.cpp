/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "ros/landmarks.hpp"
#include "train/hallway_orbit.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

using namespace OASIS::TRAIN;
using namespace OASIS::LOCALIZATION;
using namespace std::chrono_literals;

namespace
{
class FollowTest : public testing::Test
{
protected:
  const Scene scene{SurveyPath()};
  const DeskPoses desks = *ReadDesks(DeskLandmarks(DESK_SURVEY));
  const HallwayOrbit orbit{scene.hallway, desks, Lens{scene.hallwayK}};
  const double far = scene.Distance(34) - .080;
  const double near = scene.Distance(74) - .080;
  OrbitPlayback playback;
  bool followBoxcar{true};
  OrbitPlayback::Time start{};

  void SetUp() override { playback.SetHudOpen(true); }

  std::optional<double> Frame(int i, double s, double v, bool missing = false, bool fix = true)
  {
    // Simulated exposure cadence of 20 Hz
    const auto t = i * 50ms;
    std::optional<OrbitSample> sample;
    if (!missing)
      sample = OrbitSample{std::fmod(s, scene.Length()), v, t};
    return playback.Update(start + t, fix, scene, t, sample, followBoxcar);
  }
};

TEST_F(FollowTest, AlternateLiveAndTrackingLapsAtDifferentSpeeds)
{
  for (double v : {.45, .736, .82})
  {
    playback.SetHudOpen(false);
    playback.SetHudOpen(true);
    unsigned turns = 0;
    double previous = -1;
    for (int i = 0; i < 2000; ++i)
    {
      const double s = .09 + i * .05 * v;
      if (s > far + 3.5 * scene.Length())
        break;
      const auto elapsed = Frame(i, s, v);
      const double laps = (s - far) / scene.Length();
      const bool follow = (laps >= 0 && laps < 1) || (laps >= 2 && laps < 3);
      ASSERT_EQ(bool(elapsed), follow) << s;
      ASSERT_EQ(bool(playback.Focus()), follow);
      if (elapsed)
      {
        if (previous < 0)
          ++turns;
        EXPECT_GT(*elapsed, previous);
        const auto expected = scene.Pose(s) * cv::Vec3d(.080, 0, .073);
        EXPECT_LT(cv::norm(playback.Focus()->target - expected), 1e-9);
      }
      previous = elapsed.value_or(-1.);
    }
    EXPECT_EQ(turns, 2u);
  }
}

TEST_F(FollowTest, GeneralRotationIgnoresMovingTrainThroughTurnAndLivePause)
{
  followBoxcar = false;
  for (int i = 0; i <= 380; ++i)
  {
    const auto elapsed = Frame(i, .1 + .037 * i, .74);
    if (i < 320)
      EXPECT_EQ(elapsed, i / 20.);
    else if (i < 380)
      EXPECT_FALSE(elapsed);
    else
      EXPECT_EQ(elapsed, 0.);
    EXPECT_FALSE(playback.Focus());
  }
}

TEST_F(FollowTest, TogglingOffClearsLockAndReenablingRequiresFreshMotion)
{
  for (int i = 0; i < 150; ++i)
    Frame(i, .1 + .037 * i, .74);
  ASSERT_TRUE(playback.Focus());
  followBoxcar = false;
  EXPECT_EQ(Frame(150, 5.65, .74), 0.);
  EXPECT_FALSE(playback.Focus());
  followBoxcar = true;
  EXPECT_EQ(Frame(151, 5.687, .74), .05);
  EXPECT_FALSE(playback.Focus());
  for (int i = 152; i <= 420; ++i)
    Frame(i, .1 + .037 * i, .74);
  EXPECT_TRUE(playback.Focus());
}

TEST_F(FollowTest, SlowForwardTravelAndSpeedChangesFollowDistance)
{
  // Creep below parked velocity noise, then accelerate into a curve.
  // A steady-clock turn would finish long before the first apex.
  double s = .1;
  double v = .035;
  double last = -1.;
  for (int i = 0; s < far + scene.Length() + .2; ++i)
  {
    const double next = s < far + .2 ? v : .55 + .32 * std::sin((s - far) * 2.);
    v += std::clamp(next - v, -.03, .03);
    const auto elapsed = Frame(i, s, v);
    if (s > 1. && s < far - .01)
      ASSERT_FALSE(elapsed);
    if (s > far + .01 && s < far + scene.Length() - .05)
    {
      ASSERT_TRUE(playback.Focus()) << s;
      ASSERT_TRUE(elapsed);
      ASSERT_GT(*elapsed, last);
      last = *elapsed;
      EXPECT_LT(cv::norm(playback.Focus()->target - scene.Pose(s) * cv::Vec3d(.080, 0., .073)),
                .05);
    }
    s += v * .05;
  }
  EXPECT_GT(last, 15.);
  EXPECT_FALSE(playback.Focus());
}

TEST_F(FollowTest, RegisteredCrossingCanSpanMoreThanHalfAnAxleChord)
{
  // A dropped frame at 1.2 m/s straddles the apex by 120 mm
  for (int i = 0; i <= 68; ++i)
    ASSERT_FALSE(Frame(i, far - .01 + (i - 68) * .06, 1.2));
  ASSERT_TRUE(Frame(70, far + .11, 1.2));
  ASSERT_TRUE(playback.Focus());
  EXPECT_LT(cv::norm(playback.Focus()->target - scene.Pose(far + .11) * cv::Vec3d(.08, 0., .073)),
            1e-9);
}

TEST_F(FollowTest, MissedRegistrationWaitsForTheNextApex)
{
  for (int i = 0; i < 250; ++i)
    ASSERT_FALSE(Frame(i, .1 + .04 * i, .8, false, i < 100 || i > 110));
  EXPECT_FALSE(playback.Focus());
  for (int i = 250; i <= 360; ++i)
    Frame(i, .1 + .04 * i, .8);
  EXPECT_TRUE(playback.Focus());
}

TEST_F(FollowTest, OpeningOnTheStraightWaitsForStation)
{
  for (int i = 0; i < 340; ++i)
  {
    const double s = 2. + .04 * i;
    const auto elapsed = Frame(i, s, .8);
    ASSERT_EQ(bool(elapsed), s >= far + scene.Length());
  }
}

TEST_F(FollowTest, StationIsTheClosePassAndTheWallPassStaysCentered)
{
  double minimum = 100.;
  double closest = 0.;
  int behind = 0;
  cv::Vec3d last{};
  double angle = 0.;
  const auto center =
      (desks[0].translation() + desks[1].translation() + desks[2].translation()) / 3;
  for (int i = 0; i <= 400; ++i)
  {
    const double s = .1 + .037 * i;
    const auto elapsed = Frame(i, s, .74);
    const auto& focus = playback.Focus();
    const auto view = orbit.View(elapsed.value_or(0.), focus);
    const auto eye = view.inv().translation();
    const auto offset = eye - center;
    if (i > 0)
    {
      const double step =
          std::atan2(last.cross(offset)[2], last[0] * offset[0] + last[1] * offset[1]);
      EXPECT_GE(step, -1e-10);
      EXPECT_LT(step, .045);
      angle += step;
    }
    last = offset;
    if (!focus)
    {
      EXPECT_EQ(view.matrix, scene.hallway.matrix);
      continue;
    }
    const double d = cv::norm(eye - focus->target);
    if (d < minimum)
    {
      minimum = d;
      closest = s;
    }
    if (focus->weight == 1.)
    {
      const auto optical = view * focus->target;
      ASSERT_GT(optical[2], 0.);
      EXPECT_NEAR(optical[0], 0., 1e-9);
      EXPECT_NEAR(optical[1], 0., 1e-9);
      if (eye[1] < WALL_Y)
        ++behind;
    }
  }
  EXPECT_GT(behind, 30);
  EXPECT_NEAR(angle, 2 * CV_PI, 1e-8);
  EXPECT_NEAR(closest, near, .06);
}

TEST_F(FollowTest, CoastsOnRailThroughTheTurnAndWrapWithoutNewImages)
{
  for (int i = 0; i < 310; ++i)
  {
    const double s = .1 + .037 * i;
    const bool lost = (s >= 9.15 && s < 9.55) || (s > 9.70 && s < 10.15);
    const auto elapsed = Frame(i, s, .74, lost, !lost);
    if (s < far)
      continue;
    ASSERT_TRUE(elapsed);
    ASSERT_TRUE(playback.Focus());
    EXPECT_LT(cv::norm(playback.Focus()->target - scene.Pose(s) * cv::Vec3d(.080, 0, .073)), 1e-9);
  }
}

TEST_F(FollowTest, NoJumpOnReappearanceOrIsolatedWrongIdentity)
{
  double prior = 0.;
  for (int i = 0; i < 250; ++i)
  {
    double s = .1 + .037 * i;
    if (i >= 165)
      s -= .10;
    const double reported = i == 198 ? s + 3. : s;
    const auto elapsed = Frame(i, reported, .74, i >= 155 && i < 165);
    if (i < 125)
      continue;
    ASSERT_TRUE(elapsed);
    if (prior > 0.)
    {
      EXPECT_GT(*elapsed, prior);
      EXPECT_LT(*elapsed - prior, .08);
    }
    prior = *elapsed;
    if (i == 165)
    {
      EXPECT_GT(cv::norm(playback.Focus()->target - scene.Pose(s) * cv::Vec3d(.080, 0, .073)), .08);
    }
    if (i > 210)
    {
      EXPECT_LT(cv::norm(playback.Focus()->target - scene.Pose(s) * cv::Vec3d(.080, 0, .073)),
                .005);
    }
  }
}

TEST_F(FollowTest, OldSupportExpiresEvenWhenSceneRepliesContinue)
{
  for (int i = 0; i <= 150; ++i)
    Frame(i, .1 + .037 * i, .74);
  ASSERT_TRUE(playback.Focus());
  for (int i = 151; i <= 460; ++i)
  {
    const auto t = i * 50ms;
    const OrbitSample stale{.1 + .037 * i, .74, 7500ms};
    playback.Update(start + t, true, scene, t, stale);
    if (i == 195)
    {
      ASSERT_TRUE(playback.Focus());
      EXPECT_EQ(playback.Focus()->weight, 0.);
    }
  }
  EXPECT_FALSE(playback.Focus());
  EXPECT_FALSE(playback.Running());
}

TEST_F(FollowTest, ParkedJitterAndInvalidDataLeaveTheTimedOrbitAlone)
{
  for (int i = 0; i < 320; ++i)
  {
    const double v = i == 70 ? std::numeric_limits<double>::quiet_NaN() : .03;
    EXPECT_EQ(Frame(i, .1 + .005 * std::sin(i), v), i / 20.);
    EXPECT_FALSE(playback.Focus());
  }
  EXPECT_FALSE(Frame(320, .1, 0.));
  EXPECT_EQ(Frame(380, .1, 0.), 0.);
}

TEST_F(FollowTest, StopDissolvesTheLockAndFinishesForward)
{
  double previous = -1.;
  bool completed = false;
  for (int i = 0; i < 500; ++i)
  {
    const auto elapsed = Frame(i, .1 + .037 * std::min(i, 160), i < 160 ? .74 : 0.);
    if (i < 155)
      continue;
    if (!elapsed)
    {
      completed = true;
      break;
    }
    EXPECT_GE(*elapsed, previous);
    previous = *elapsed;
  }
  EXPECT_TRUE(completed);
  EXPECT_FALSE(playback.Focus());
  EXPECT_GT(previous, 15.9);
}

TEST_F(FollowTest, DuplicateAndReorderedExposuresCannotWindBackTheCamera)
{
  for (int i = 0; i < 150; ++i)
    Frame(i, .1 + .037 * i, .74);
  const auto last = Frame(150, 5.65, .74);
  ASSERT_TRUE(last);
  EXPECT_EQ(Frame(150, 5.49, .10), last);
  EXPECT_EQ(Frame(149, 5.44, .10), last);
  EXPECT_GT(Frame(151, 5.687, .74), last);
}

TEST_F(FollowTest, ReturnsHomeFromAnIdleFlybyInTimeForDeparture)
{
  for (int i = 0; i < 160; ++i)
    Frame(i, .1, 0.);
  for (int i = 0; i <= 120; ++i)
  {
    const double rear = .1 + .037 * i;
    const auto elapsed = Frame(160 + i, rear, .74);
    if (i > 90 && rear < far)
    {
      EXPECT_FALSE(elapsed);
    }
  }
  EXPECT_TRUE(playback.Focus());
}

TEST_F(FollowTest, FastDepartureReachesHomeBeforeFirstFarTurn)
{
  // Start during the longest return, halfway through the idle turn
  for (int i = 0; i < 160; ++i)
    Frame(i, .1, 0.);
  for (int i = 0; i < 100; ++i)
  {
    const double rear = .1 + .075 * i;
    const auto elapsed = Frame(160 + i, rear, 1.5);
    if (rear > far - .2 && rear < far)
      EXPECT_FALSE(elapsed);
    ASSERT_EQ(bool(playback.Focus()), rear >= far);
  }
}

TEST_F(FollowTest, ClockResetCannotBridgeTwoTrackingEpochs)
{
  for (int i = 0; i <= 150; ++i)
    Frame(i, .1 + .037 * i, .74);
  ASSERT_TRUE(playback.Focus());
  const auto t = start + 8s;
  ASSERT_TRUE(playback.Update(t, true, scene, 0ns, OrbitSample{5.7, .74, 0ns}));
  // The old lock must fade even if new-epoch fixes agree with extrapolation
  ASSERT_TRUE(playback.Update(t + 1s, true, scene, 1s, OrbitSample{6.44, .74, 1s}));
  ASSERT_TRUE(playback.Focus());
  EXPECT_EQ(playback.Focus()->weight, 0.);
}

TEST_F(FollowTest, ClosingClearsLockAndManualTurnUsesTheOriginalTimer)
{
  for (int i = 0; i < 150; ++i)
    Frame(i, .1 + .037 * i, .74);
  ASSERT_TRUE(playback.Focus());
  playback.SetHudOpen(false);
  EXPECT_FALSE(playback.Running());
  EXPECT_FALSE(playback.Focus());
  EXPECT_FALSE(Frame(151, 5.7, .74));
  playback.Start(start + 8s);
  EXPECT_EQ(Frame(200, 7.5, .74), 2.);
  EXPECT_FALSE(Frame(480, 7.5, 0.));
}
} // namespace
