/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "apriltag/tag_overlay.hpp"
#include "train/messages.hpp"
#include "train/overlay.hpp"

#include <gtest/gtest.h>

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

TEST(TrainFilter, HistoryIsCausalAndPredictionExpires)
{
  Tracker filter(10);
  State a = Observation(10, 9.98);
  a.views = 1;
  EXPECT_FALSE(filter.Correct(a));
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

TEST(TrainOverlay, StationaryTagRemainsAndInkIsUntouched)
{
  Overlay hallway(true);
  cv::Mat pixels(1080, 1920, CV_8UC3, cv::Scalar(43, 42, 41));
  apriltag_msgs::msg::AprilTagDetectionArray tags;
  auto& tag = tags.detections.emplace_back();
  tag.family = "tag36h11";
  tag.id = 0;
  for (int i = 0; i < 4; ++i)
  {
    tag.corners[i].x = (i == 0 || i == 3) ? 64.5 : 144.5;
    tag.corners[i].y = i < 2 ? 144.5 : 64.5;
  }
  hallway.Draw(pixels, nullptr, &tags, 1.);
  EXPECT_EQ(pixels.at<cv::Vec3b>(104, 68), cv::Vec3b(43, 42, 41));
  EXPECT_EQ(pixels.at<cv::Vec3b>(104, 62), cv::Vec3b(208, 224, 64));
  EXPECT_EQ(pixels.at<cv::Vec3b>(79, 79), cv::Vec3b(255, 255, 255));
  EXPECT_EQ(pixels.at<cv::Vec3b>(79, 99), cv::Vec3b(0, 0, 0));
  cv::Mat next(1080, 1920, CV_8UC3, cv::Scalar(43, 42, 41));
  hallway.Draw(next, nullptr, nullptr, 1.5);
  EXPECT_EQ(cv::norm(pixels, next, cv::NORM_INF), 0.);
}

TEST(TrainOverlay, HallwayRendersOnlyValidCarOverDepth)
{
  Scene scene(SurveyPath());
  auto state = Observation(10, .128);
  auto reply = StaticScene(scene);
  Overlay hallway(true);
  cv::Mat pixels(1080, 1920, CV_8UC3, cv::Scalar(71, 44, 28));
  cv::Mat original = pixels.clone();
  hallway.Draw(pixels, &reply, nullptr, 10.);
  EXPECT_EQ(cv::norm(pixels, original, cv::NORM_INF), 0.);
  SetCar(reply, scene, state);
  hallway.Draw(pixels, &reply, nullptr, 10.);
  const cv::Rect car(1520, 440, 95, 95);
  EXPECT_GT(cv::norm(pixels(car), original(car), cv::NORM_INF), 50.);
  original(car).copyTo(pixels(car));
  EXPECT_EQ(cv::norm(pixels, original, cv::NORM_INF), 0.);
}
