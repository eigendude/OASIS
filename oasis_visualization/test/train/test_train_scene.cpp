/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/messages.hpp"
#include "train/registration.hpp"

#include <array>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

using namespace OASIS::TRAIN;
namespace
{
State Observation(double t, double s)
{
  State fix;
  fix.time = t;
  fix.observedNs = static_cast<int64_t>(t * 1e9);
  fix.mean[0] = s;
  fix.views = 6;
  fix.cov = {.0001, 0, 0, -1};
  return fix;
}
} // namespace

TEST(TrainScene, RouteAndPose)
{
  Scene scene(SurveyPath());
  EXPECT_NEAR(scene.Length(), 9.909239, .000001);
  EXPECT_LT(cv::norm(scene.Point(.128)), 1e-8);
  EXPECT_LT(cv::norm(scene.Point(-.03) - scene.Point(scene.Length() - .03)), 1e-8);
  EXPECT_NEAR(scene.Point(0)[2], -.0064, 1e-6);
  auto out = StaticScene(scene);
  SetCar(out, scene, Observation(10, .128));
  EXPECT_NEAR(out.boxcar.pose.position.x, .443, .001);
  EXPECT_NEAR(out.boxcar_j1.pose.position.x, 0, 1e-6);
  EXPECT_GT(out.boxcar.covariance[0], out.boxcar_j1.covariance[0]);
  EXPECT_NEAR(out.tags[0].pose.position.x, 0, .001);
  EXPECT_LT(cv::norm(Transform(out.boxcar).translation() - scene.world.translation()), .00001);
}

TEST(TrainScene, SurveyClosesAndCarriesWorldUncertainty)
{
  Scene scene(SurveyPath());
  const auto survey = RailSurvey(scene);
  ASSERT_EQ(survey.header.frame_id, "world");
  EXPECT_EQ(survey.joints[1].center, survey.j1.pose.position);
  EXPECT_EQ(survey.joints.front().center, survey.joints.back().center);
  EXPECT_NEAR(survey.joints.back().distance_m, scene.Length(), 1e-8);
  double previous = -1.;
  for (const auto& joint : survey.joints)
  {
    EXPECT_GT(joint.distance_m, previous);
    previous = joint.distance_m;
    EXPECT_GT(joint.covariance[0], 0.);
    EXPECT_GT(joint.covariance[4], 0.);
    EXPECT_GT(joint.covariance[8], 0.);
    const auto& v = joint.planar_tangent;
    EXPECT_NEAR(cv::norm(cv::Vec3d(v.x, v.y, v.z)), 1., .05);
  }
}

TEST(TrainFilter, PredictionPreservesOriginalExposureToTheNanosecond)
{
  Scene scene(SurveyPath());
  Tracker filter(scene.Length());
  State obs = Observation(1797609600., .128);
  obs.observedNs += 23;
  ASSERT_TRUE(filter.Correct(obs));
  auto out = StaticScene(scene);
  auto future = filter.At(obs.time + .1);
  ASSERT_TRUE(future);
  SetCar(out, scene, *future);
  EXPECT_EQ(out.boxcar_observation.stamp.sec, 1797609600);
  EXPECT_EQ(out.boxcar_observation.stamp.nanosec, 23u);
}

TEST(TrainFilter, OnlyStationCanInitializeAndCorrectAlone)
{
  Scene scene(SurveyPath());
  Tracker filter(scene.Length());
  auto obs = Observation(10, .130);
  for (const auto mask : {0, 2, 4, 8, 9})
  {
    obs.views = mask;
    EXPECT_FALSE(filter.Correct(obs));
  }
  obs.views = 1;
  obs.mean[0] = 4.;
  EXPECT_FALSE(filter.Correct(obs));
  obs.mean[0] = .130;
  obs.observedNs += 23;
  ASSERT_TRUE(filter.Correct(obs));
  EXPECT_FALSE(filter.Correct(obs));
  const auto state = filter.At(10.05);
  ASSERT_TRUE(state);
  auto reply = StaticScene(scene);
  SetCar(reply, scene, *state);
  EXPECT_TRUE(reply.boxcar_valid);
  EXPECT_EQ(reply.track.cameras, 1);
  EXPECT_EQ(reply.boxcar_observation.stamp.nanosec, 23u);
  EXPECT_NEAR(reply.track.position_m, .130, 1e-6);
  obs = Observation(10.1, .132);
  obs.views = 1;
  EXPECT_TRUE(filter.Correct(obs));
  EXPECT_FALSE(filter.At(12.2));
  obs = Observation(12.3, scene.Length() - .116);
  obs.views = 1;
  EXPECT_TRUE(filter.Correct(obs));
}

TEST(TrainFilter, HistoryIsCausalAndPredictionExpires)
{
  Tracker filter(10);
  State a = Observation(10, 9.98);
  a.views = 5;
  a.mean[1] = .4;
  a.cov(1, 1) = .01;
  ASSERT_TRUE(filter.Correct(a));
  EXPECT_FALSE(filter.At(9.99));
  const auto prediction = filter.At(10.08);
  ASSERT_TRUE(prediction);
  EXPECT_NEAR(prediction->mean[0], 10.012, 1e-5);
  EXPECT_TRUE(filter.Correct(Observation(10.1, .02)));
  EXPECT_NEAR(filter.At(10.08)->mean[0], prediction->mean[0], 1e-10);
  EXPECT_NEAR(filter.At(10.1)->mean[0], 10.02, .001);
  EXPECT_FALSE(filter.Correct(a));
  EXPECT_FALSE(filter.At(12.2));
  EXPECT_FALSE(filter.Correct(Observation(10.15, 4)));
  EXPECT_TRUE(filter.Correct(Observation(10.22, 4.01)));
  EXPECT_NEAR(filter.At(10.23)->mean[0], 4.01, .001);
}

TEST(TrainFilter, ReplayTraceRecordsSequentialUpdatesWithoutChangingTheFilter)
{
  using Event = TrackerTrace::Event;
  Tracker reference(10), replay(10);
  std::array<TrackerTrace::Step, 8> steps;
  TrackerTrace trace(steps);
  State obs = Observation(1, 9.99);
  const Drive drive{1, .4, 12, 4, .2, .8, true};
  for (auto* filter : {&reference, &replay})
    filter->Input(drive);
  ASSERT_TRUE(reference.Correct(obs));
  ASSERT_TRUE(replay.Correct(obs, &trace));
  EXPECT_EQ(trace.event, Event::INITIALIZED);
  ASSERT_TRUE(trace.posterior);
  EXPECT_FALSE(trace.last || trace.gate || trace.prior || trace.velocity);

  obs = Observation(1.08, .004);
  obs.mean[1] = .12;
  obs.cov(1, 1) = .01;
  ASSERT_TRUE(reference.Correct(obs));
  ASSERT_TRUE(replay.Correct(obs, &trace));
  EXPECT_EQ(trace.event, Event::CORRECTED);
  ASSERT_TRUE(trace.last && trace.measurement && trace.prior && trace.posterior);
  EXPECT_EQ(trace.last->observedNs, 1000000000);
  EXPECT_EQ(trace.measurement->observedNs, obs.observedNs);
  ASSERT_EQ(trace.count, 2u);
  ASSERT_TRUE(steps[0].drive && steps[1].drive);
  EXPECT_EQ(steps[0].drive->volts, drive.volts);
  EXPECT_NEAR(steps[0].duration + steps[1].duration, .08, 1e-12);
  ASSERT_TRUE(trace.gate && trace.position && trace.velocity);
  EXPECT_NEAR(trace.gate->residual, 10.004 - trace.prior->mean[0], 1e-12);
  EXPECT_EQ(trace.position->variance, trace.prior->cov(0, 0) + obs.cov(0, 0));
  const auto expected = trace.prior->mean + trace.position->gain * trace.position->residual +
                        trace.velocity->gain * trace.velocity->residual;
  EXPECT_LT(cv::norm(expected - trace.posterior->mean), 1e-12);
  ASSERT_TRUE(reference.At(obs.time));
  EXPECT_EQ(reference.At(obs.time)->cov, trace.posterior->cov);
  EXPECT_EQ(reference.At(obs.time)->mean, trace.posterior->mean);

  ASSERT_TRUE(replay.At(1.6, &trace));
  EXPECT_EQ(trace.event, Event::PREDICTED);
  EXPECT_GT(trace.count, steps.size());
  EXPECT_FALSE(trace.measurement || trace.posterior || trace.gate || trace.position ||
               trace.velocity);
  ASSERT_TRUE(replay.Correct(Observation(1.59, .02), &trace));
  EXPECT_FALSE(trace.velocity);
  ASSERT_TRUE(replay.At(1.65, &trace));
  ASSERT_GT(trace.count, 0u);
  EXPECT_FALSE(steps[0].drive);
  EXPECT_FALSE(replay.At(4, &trace));
  EXPECT_EQ(trace.event, Event::UNAVAILABLE);
  EXPECT_FALSE(trace.prior);
}

TEST(TrainFilter, ReplayDistinguishesInvalidCandidateAndReacquisition)
{
  using Event = TrackerTrace::Event;
  Tracker filter(10);
  TrackerTrace trace;
  ASSERT_TRUE(filter.Correct(Observation(1, 2), &trace));
  ASSERT_FALSE(filter.Correct(Observation(1, 3), &trace));
  EXPECT_EQ(trace.event, Event::REJECTED);
  ASSERT_FALSE(filter.Correct(Observation(1.05, 4), &trace));
  EXPECT_EQ(trace.event, Event::CANDIDATE);
  EXPECT_TRUE(trace.prior && trace.gate);
  EXPECT_FALSE(trace.posterior || trace.position);
  ASSERT_TRUE(filter.Correct(Observation(1.1, 4.01), &trace));
  EXPECT_EQ(trace.event, Event::REACQUIRED);
  ASSERT_TRUE(trace.last && trace.posterior);
  EXPECT_EQ(trace.last->mean[0], 2);
  EXPECT_EQ(trace.posterior->mean[0], 4.01);
  EXPECT_FALSE(trace.position);
}

TEST(TrainFilter, SlipAndStaleCommands)
{
  Tracker rolling(10), slipping(10), stale(10);
  auto obs = Observation(1, 2);
  obs.cov(1, 1) = .001;
  for (auto* k : {&rolling, &slipping, &stale})
    ASSERT_TRUE(k->Correct(obs));
  rolling.Input({1, .6, 12, 6, .05, .2, true});
  slipping.Input({1, .6, 12, 6, 1, 9, true});
  stale.Input({.1, .6, 12, 6, .1, .2, true});
  EXPECT_GT(rolling.At(1.3)->mean[0], slipping.At(1.3)->mean[0]);
  EXPECT_GT(slipping.At(1.3)->cov(0, 0), rolling.At(1.3)->cov(0, 0));
  EXPECT_NEAR(stale.At(1.3)->mean[0], 2, 1e-8);
  EXPECT_FALSE(rolling.At(5));
}
