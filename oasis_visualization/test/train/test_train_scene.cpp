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
  Overlay hallway(Overlay::View::Hallway);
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
  Query::Response pose;
  pose.hallway_valid = true;
  pose.hallway =
      Distribution(cv::Affine3d(cv::Matx33d::eye(), cv::Vec3d(0, 0, -2)), cv::Matx33d::zeros(), 0);
  hallway.Draw(pixels, &pose, &tags, 1.);
  EXPECT_EQ(pixels.at<cv::Vec3b>(104, 68), cv::Vec3b(43, 42, 41));
  EXPECT_EQ(pixels.at<cv::Vec3b>(104, 62), cv::Vec3b(208, 224, 64));
  EXPECT_EQ(pixels.at<cv::Vec3b>(79, 79), cv::Vec3b(255, 255, 255));
  EXPECT_EQ(pixels.at<cv::Vec3b>(79, 99), cv::Vec3b(0, 0, 0));
  cv::Mat next(1080, 1920, CV_8UC3, cv::Scalar(43, 42, 41));
  hallway.Draw(next, &pose, nullptr, 1.5);
  EXPECT_EQ(cv::norm(pixels, next, cv::NORM_INF), 0.);
}

TEST(TrainOverlay, HallwayRendersOnlyValidCarOverDepth)
{
  Scene scene(SurveyPath());
  auto state = Observation(10, .128);
  auto reply = StaticScene(scene);
  Overlay hallway(Overlay::View::Hallway);
  cv::Mat pixels(1080, 1920, CV_8UC3, cv::Scalar(71, 44, 28));
  cv::Mat original = pixels.clone();
  hallway.Draw(pixels, &reply, nullptr, 10.);
  EXPECT_EQ(cv::norm(pixels, original, cv::NORM_INF), 0.);
  reply.hallway_valid = true;
  reply.hallway = Distribution(scene.world * scene.hallway.inv(), cv::Matx33d::zeros(), 0);
  hallway.Draw(pixels, &reply, nullptr, 10.);
  EXPECT_GT(cv::norm(pixels, original, cv::NORM_INF), 0.);
  original = pixels.clone();
  pixels.setTo(cv::Scalar(71, 44, 28));
  SetCar(reply, scene, state);
  hallway.Draw(pixels, &reply, nullptr, 10.);
  const cv::Rect car(1520, 440, 95, 95);
  EXPECT_GT(cv::norm(pixels(car), original(car), cv::NORM_INF), 50.);
  original(car).copyTo(pixels(car));
  EXPECT_EQ(cv::norm(pixels, original, cv::NORM_INF), 0.);
}

TEST(TrainScene, HallwayTracksARelocatedCameraWithoutWorldPrint)
{
  Scene scene(SurveyPath());
  const auto initial = scene.hallway * scene.world.inv();
  const cv::Affine3d motion(cv::Vec3d(.03, -.055, .04), cv::Vec3d(.125, -.04, .035));
  const auto moved = motion * initial;
  Corners detections;
  for (int id : {1, 5, 8, 9})
  {
    auto& quad = detections[id].emplace();
    for (int j = 0; j < 4; ++j)
      quad[j] = Lens{scene.hallwayK}.Project(moved *
                                             cv::Vec3d(scene.hallwayTags.ptr<double>(id * 4 + j)));
  }
  auto pose = RegisterHallway(scene, detections, initial);
  ASSERT_TRUE(pose);
  EXPECT_LT(cv::norm(pose->matrix - moved.matrix), 1e-5);
  for (auto& p : *detections[9])
    p.x += 85;
  pose = RegisterHallway(scene, detections, initial);
  ASSERT_TRUE(pose);
  EXPECT_LT(cv::norm(pose->matrix - moved.matrix), 1e-5);
  detections[9].reset();
  detections[8].reset();
  EXPECT_TRUE(RegisterHallway(scene, detections, initial));
  detections[5].reset();
  EXPECT_FALSE(RegisterHallway(scene, detections, initial));
}

TEST(TrainOverlay, StationDrawsCellsAndRailsBelowBrightOutlinedCar)
{
  Scene scene(SurveyPath());
  auto reply = StaticScene(scene);
  Overlay station(Overlay::View::Station);
  const cv::Scalar background(24, 24, 24);
  cv::Mat empty(480, 640, CV_8UC3, background);
  cv::Mat rails = empty.clone();
  std::vector<cv::Point2f> corners;
  for (int y = 1; y < 7; ++y)
    for (int x = 1; x < 9; ++x)
      corners.emplace_back(150 + 30 * x, 24 + 30 * y);
  station.Draw(rails, &reply, nullptr, 1., corners);
  EXPECT_GT(rails.at<cv::Vec3b>(35, 195)[0], 120);
  EXPECT_LT(rails.at<cv::Vec3b>(35, 165)[0], 30);
  EXPECT_GT(cv::norm(rails.rowRange(350, 450), empty.rowRange(350, 450), cv::NORM_INF), 90);
  auto car = empty.clone();
  SetCar(reply, scene, Observation(1, .128));
  station.Draw(car, &reply, nullptr, 1., corners);
  cv::Mat mask;
  const auto rim = cv::Scalar(208, 224, 64);
  cv::inRange(car, rim, rim, mask);
  EXPECT_GT(cv::countNonZero(mask.rowRange(255, 460)), 1200);
  cv::inRange(car, cv::Scalar(0, 140, 190), cv::Scalar(65, 255, 255), mask);
  EXPECT_GT(cv::countNonZero(mask), 10000);
  EXPECT_GT(cv::norm(rails.rowRange(350, 450), car.rowRange(350, 450), cv::NORM_INF), 100);
}
